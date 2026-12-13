//
// Created by root on 2026/10/12.
//

#include "rm_chassis_controllers/auto_suspension.h"
#include <algorithm>
#include <cmath>

namespace rm_chassis_controllers
{
bool AutoSuspensionController::init(hardware_interface::RobotHW* robot_hw, ros::NodeHandle& root_nh,
                                      ros::NodeHandle& controller_nh)
{
  if (!OmniController::init(robot_hw, root_nh, controller_nh)) return false;

  chassis_follow_sub_ =
      controller_nh.subscribe("/cmd_chassis", 10, &AutoSuspensionController::ChassisFollowCallBack, this);
  cmd_sub_ = controller_nh.subscribe("/cmd_auto_suspension", 1, &AutoSuspensionController::AutoSuspensionCallback, this);

  XmlRpc::XmlRpcValue flipper_joints;
  controller_nh.getParam("flipper_joints", flipper_joints);
  controller_nh.param("enable_leg_feedforward", enable_leg_feedforward_, true);
  stretch_coff_A_ = getParam(controller_nh, "stretch_coff_A_", 0.);
  stretch_coff_k_ = getParam(controller_nh, "stretch_coff_k_", 0.);
  shrink_coff_A_ = getParam(controller_nh, "shrink_coff_A_", 0.);
  shrink_coff_k_ = getParam(controller_nh, "shrink_coff_k_", 0.);
  feedforward_offset = getParam(controller_nh, "feed_forward_offset", 0.);
  before_release_time_ = getParam(controller_nh, "before_release_time", 0.);

  rotation_threshold_ = getParam(controller_nh, "rotation_threshold", getParam(controller_nh, "pitch_threshold", 0.));
  pos_tolerance_ = getParam(controller_nh, "pos_tolerance", 0.0);
  flipper_cmd_vel_coff_ = getParam(controller_nh, "flipper_cmd_vel_coff", 0.);
  sus_cmd_vel_coff_ = getParam(controller_nh, "sus_cmd_vel_coff", 0.);
  sus_roll_cmd_vel_coff_ = getParam(controller_nh, "sus_roll_cmd_vel_coff", 0.);
  sus_upper_pos_ = getParam(controller_nh, "sus_upper_pos", 0.);
  sus_lower_pos_ = getParam(controller_nh, "sus_lower_pos", 0.);
  flipper_upper_pos_ = getParam(controller_nh, "flipper_upper_pos", 0.);
  flipper_lower_pos_ = getParam(controller_nh, "flipper_lower_pos", 0.);

  const int checking_count = getParam(controller_nh, "checking_count", 0);
  checking_load_count_ = getParam(controller_nh, "checking_load_count", checking_count);
  checking_low_count_ = getParam(controller_nh, "checking_low_count", checking_count);
  load_effort_threshold_ = getParam(controller_nh, "load_effort_threshold", 0.);
  low_effort_threshold_ = getParam(controller_nh, "low_effort_threshold", 0.);
  reset_flipper_tolerance_ = getParam(controller_nh, "reset_flipper_tolerance", 0.05);
  auto_reset_delay_ = getParam(controller_nh, "auto_reset_delay", 0.);
  if (checking_load_count_ > 0 && checking_low_count_ > 0)
  {
    if (std::isfinite(load_effort_threshold_) && std::isfinite(low_effort_threshold_) &&
        low_effort_threshold_ >= 0. && load_effort_threshold_ > low_effort_threshold_ &&
        std::isfinite(reset_flipper_tolerance_) && reset_flipper_tolerance_ > 0. &&
        std::isfinite(auto_reset_delay_) && auto_reset_delay_ >= 0.)
    {
      const int filter_count = std::max(1, getParam(controller_nh, "effort_filter_count", 1));
      left_leg_.support_effort_filter = std::make_unique<MovingAverageFilter<double>>(filter_count);
      right_leg_.support_effort_filter = std::make_unique<MovingAverageFilter<double>>(filter_count);
    }
    else
      ROS_WARN("Invalid automatic suspension reset parameters. Automatic reset disabled.");
  }

  ros::NodeHandle l_sus_nh = ros::NodeHandle(controller_nh, "suspension_leg/left");
  ros::NodeHandle r_sus_nh = ros::NodeHandle(controller_nh, "suspension_leg/right");
  left_leg_.ctrl = std::make_unique<effort_controllers::JointPositionController>();
  right_leg_.ctrl = std::make_unique<effort_controllers::JointPositionController>();
  if (!left_leg_.ctrl->init(effort_joint_interface_, l_sus_nh) ||
      !right_leg_.ctrl->init(effort_joint_interface_, r_sus_nh))
  {
    ROS_ERROR("Failed to init suspension joints");
    return false;
  }
  
  for (const auto& flipper_joint : flipper_joints)
  {
    ros::NodeHandle nh_flipper = ros::NodeHandle(controller_nh, "flipper_joints/" + flipper_joint.first);
    flipper_ctrls_.push_back(std::make_shared<effort_controllers::JointPositionController>());
    if (!flipper_ctrls_.back()->init(effort_joint_interface_, nh_flipper))
    {
      ROS_ERROR("Failed to init flipper_joint");
      return false;
    }
  }
  
  imu_sensor_handle_ = robot_hw->get<hardware_interface::ImuSensorInterface>()->getHandle(
      getParam(controller_nh, "imu_name", std::string("chassis_imu")));
  return true;
}
void AutoSuspensionController::moveJoint(const ros::Time& time, const ros::Duration& period)
{
  OmniController::moveJoint(time, period);
  odom2base_q.setValue(imu_sensor_handle_.getOrientation()[0], imu_sensor_handle_.getOrientation()[1],
                       imu_sensor_handle_.getOrientation()[2], imu_sensor_handle_.getOrientation()[3]);
  odom2base.setRotation(odom2base_q);
  odom2base.setOrigin(tf2::Vector3(0, 0, 0));
  tf2::Matrix3x3(odom2base.getRotation()).getRPY(base_roll_, base_pitch_, base_yaw_);
  base_roll_rate_ = imu_sensor_handle_.getAngularVelocity()[0];
  base_pitch_rate_ = imu_sensor_handle_.getAngularVelocity()[1];
  base_yaw_rate_ = imu_sensor_handle_.getAngularVelocity()[2];
  const auto cmd = *cmd_buffer_.readFromRT();
  left_leg_.currentPos = left_leg_.ctrl->getPosition();
  right_leg_.currentPos = right_leg_.ctrl->getPosition();

  const Prompt prompt = cmd.prompt == rm_msgs::ChassisAutoSuspension::CLIMB ? Prompt::CLIMB : Prompt::RESET;
  const bool climb_requested = prompt == Prompt::CLIMB && last_prompt_ != Prompt::CLIMB;
  const bool manual_reset_requested = prompt == Prompt::RESET && cmd.reset_seq != last_reset_seq_;
  const bool was_climbing = suspension_state_ == State::CLIMBING;
  const bool auto_reset_requested = prompt == Prompt::CLIMB && was_climbing && checkAutoReset(time);
  last_prompt_ = prompt;

  if (manual_reset_requested)
    last_reset_seq_ = cmd.reset_seq;
  if (manual_reset_requested || auto_reset_requested)
    suspension_state_ = State::RESETTING;
  else if (climb_requested)
    suspension_state_ = State::CLIMBING;
  else if (suspension_state_ == State::RESETTING || prompt == Prompt::RESET)
    suspension_state_ = State::NORMAL;

  if (was_climbing && suspension_state_ != State::CLIMBING)
    clearResetChecker();

  bool extending = false;
  switch (suspension_state_)
  {
    case State::NORMAL:
      flipper_target_pos_ = flipper_lower_pos_;
      extending = levelLegs(period);
      break;
    case State::CLIMBING:
      flipper_target_pos_ = flipper_upper_pos_;
      levelLegs(period);
      break;
    case State::RESETTING:
      reset();
      break;
  }

  const auto at_lower_pos = [this](const LegModule& leg) {
    return std::abs(leg.targetPos - sus_lower_pos_) <= pos_tolerance_ &&
           std::abs(leg.currentPos - sus_lower_pos_) <= pos_tolerance_;
  };
  const bool release_ready = suspension_state_ == State::NORMAL && !extending &&
                             at_lower_pos(left_leg_) && at_lower_pos(right_leg_);

  if (release_ready)
    release_elapsed_ += period.toSec();
  else
    release_elapsed_ = 0.0;

  should_release_ = release_ready && release_elapsed_ >= before_release_time_;

  for (auto& ctrl : flipper_ctrls_)
  {
    ctrl->setCommand(flipper_target_pos_);
    ctrl->update(time, period);
  }

  for (auto* leg : { &left_leg_, &right_leg_ })
  {
    auto& ctrl = *leg->ctrl;
    if (should_release_)
    {
      ctrl.joint_.setCommand(0.0);
      continue;
    }
    ctrl.setCommand(leg->targetPos);
    ctrl.update(time, period);
    if (enable_leg_feedforward_)
    {
      const double error = leg->targetPos - leg->currentPos;
      double feedforward_effort = feedforward_offset;
      if (error > pos_tolerance_)
        feedforward_effort += stretch_coff_A_ + stretch_coff_k_ * leg->currentPos;
      else if (error < -pos_tolerance_)
        feedforward_effort += shrink_coff_A_ + shrink_coff_k_ * leg->currentPos;
      ctrl.joint_.setCommand(ctrl.joint_.getCommand() + feedforward_effort);
    }
  }
}

void AutoSuspensionController::reset()
{
  flipper_target_pos_ = flipper_lower_pos_;
  left_leg_.targetPos = sus_lower_pos_;
  right_leg_.targetPos = sus_lower_pos_;
}

bool AutoSuspensionController::levelLegs(const ros::Duration& period)
{
  const double dt = period.toSec();
  const double pitch_delta = sus_cmd_vel_coff_ * pitch_ * dt;
  const double delta_pitch = (pitch_delta < 0.0 || std::abs(pitch_) >= rotation_threshold_) ? pitch_delta : 0.0;
  const double delta_roll = std::abs(roll_) >= rotation_threshold_ ? sus_roll_cmd_vel_coff_ * roll_ * dt : 0.0;
  const double left_delta = delta_pitch - delta_roll;
  const double right_delta = delta_pitch + delta_roll;

  left_leg_.targetPos = std::max(sus_lower_pos_, std::min(sus_upper_pos_, left_leg_.targetPos + left_delta));
  right_leg_.targetPos = std::max(sus_lower_pos_, std::min(sus_upper_pos_, right_leg_.targetPos + right_delta));
  return left_delta > 0.0 || right_delta > 0.0;
}

bool AutoSuspensionController::checkAutoReset(const ros::Time& time)
{
  if (!left_leg_.support_effort_filter)
    return false;

  if (reset_checker_ == ResetChecker::WAIT_DELAY)
    return (time - auto_reset_detection_time_).toSec() >= auto_reset_delay_;

  const double left_effort = left_leg_.ctrl->joint_.getEffort();
  const double right_effort = right_leg_.ctrl->joint_.getEffort();
  if (!std::isfinite(left_effort) || !std::isfinite(right_effort))
  {
    clearResetChecker();
    return false;
  }

  const double flipper_margin = flippers_deployed_ ? 2. * reset_flipper_tolerance_ : reset_flipper_tolerance_;
  const double min_flipper_pos = flipper_upper_pos_ - flipper_margin;
  flippers_deployed_ = !flipper_ctrls_.empty() &&
                       std::all_of(flipper_ctrls_.begin(), flipper_ctrls_.end(), [min_flipper_pos](const auto& ctrl) {
                         const double position = ctrl->getPosition();
                         return std::isfinite(position) && position >= min_flipper_pos;
                       });

  left_leg_.support_effort_filter->input(std::max(left_effort, 0.));
  right_leg_.support_effort_filter->input(std::max(right_effort, 0.));

  if (reset_checker_ == ResetChecker::CHECK_LOAD)
  {
    const double support_effort = std::max(left_effort, right_effort);
    consecutive_effort_samples_ = support_effort >= load_effort_threshold_ ? consecutive_effort_samples_ + 1 : 0;
    if (consecutive_effort_samples_ >= checking_load_count_)
    {
      consecutive_effort_samples_ = 0;
      reset_checker_ = ResetChecker::CHECK_UNLOAD;
    }
    return false;
  }

  const bool unloaded = flippers_deployed_ &&
                        left_leg_.support_effort_filter->output() <= low_effort_threshold_ &&
                        right_leg_.support_effort_filter->output() <= low_effort_threshold_;
  consecutive_effort_samples_ = unloaded ? consecutive_effort_samples_ + 1 : 0;
  if (consecutive_effort_samples_ < checking_low_count_)
    return false;

  auto_reset_detection_time_ = time;
  reset_checker_ = ResetChecker::WAIT_DELAY;
  return auto_reset_delay_ == 0.;
}

void AutoSuspensionController::clearResetChecker()
{
  if (left_leg_.support_effort_filter)
  {
    left_leg_.support_effort_filter->clear();
    right_leg_.support_effort_filter->clear();
  }
  reset_checker_ = ResetChecker::CHECK_LOAD;
  consecutive_effort_samples_ = 0;
  flippers_deployed_ = false;
}

void AutoSuspensionController::AutoSuspensionCallback(const rm_msgs::ChassisAutoSuspension& msg)
{
  cmd_buffer_.writeFromNonRT(msg);
}

void AutoSuspensionController::ChassisFollowCallBack(const rm_msgs::ChassisCmd& msg)
{
  chassis_follow_frame_ = msg.follow_source_frame;
}
}  // namespace rm_chassis_controllers
PLUGINLIB_EXPORT_CLASS(rm_chassis_controllers::AutoSuspensionController, controller_interface::ControllerBase)
