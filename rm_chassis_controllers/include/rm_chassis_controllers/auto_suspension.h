//
// Created by root on 2026/10/12.
//

#pragma once

#include "rm_chassis_controllers/chassis_base.h"
#include "rm_chassis_controllers/omni.h"
#include <effort_controllers/joint_position_controller.h>
#include <hardware_interface/imu_sensor_interface.h>
#include <rm_msgs/ChassisCmd.h>
#include <rm_msgs/ChassisAutoSuspension.h>
#include <std_msgs/Bool.h>
#include <rm_common/filters/filters.h>
#include <rm_common/ros_utilities.h>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include <Eigen/QR>
#include <pluginlib/class_list_macros.hpp>

namespace rm_chassis_controllers
{
enum class Prompt
{
  RESET = 0,
  CLIMB
};

enum class ResetChecker
{
  CHECK_LOAD = 0,
  CHECK_UNLOAD,
  WAIT_DELAY
};

struct LegModule
{
  std::unique_ptr<effort_controllers::JointPositionController> ctrl;
  std::unique_ptr<MovingAverageFilter<double>> support_effort_filter;
  double currentPos{0.0};
  double targetPos{0.0};
};

class AutoSuspensionController : public OmniController
{
public:
  AutoSuspensionController() = default;
  bool init(hardware_interface::RobotHW* robot_hw, ros::NodeHandle& root_nh, ros::NodeHandle& controller_nh) override;
  void AutoSuspensionCallback(const rm_msgs::ChassisAutoSuspension& msg);
  void ChassisFollowCallBack(const rm_msgs::ChassisCmd& msg);

private:
  enum class State
  {
    NORMAL = 0,
    CLIMBING,
    RESETTING
  };

  void reset();
  bool levelLegs(const ros::Duration& period);
  bool checkAutoReset(const ros::Time& time);
  void clearResetChecker();
  void moveJoint(const ros::Time& time, const ros::Duration& period) override;

  LegModule left_leg_, right_leg_;
  std::vector<std::shared_ptr<effort_controllers::JointPositionController>> flipper_ctrls_;
  std::vector<hardware_interface::JointHandle> active_suspension_joints_{};
  std::vector<hardware_interface::JointHandle> flipper_joints_{};

  ros::Subscriber chassis_follow_sub_;
  ros::Subscriber cmd_sub_;

  hardware_interface::ImuSensorHandle imu_sensor_handle_;

  double flipper_target_pos_{ 0. };
  bool enable_leg_feedforward_{ true };
  double feedforward_offset{ 0. };
  double stretch_coff_A_{ 0. };
  double stretch_coff_k_{ 0. };
  double shrink_coff_A_{ 0. };
  double shrink_coff_k_{ 0. };
  double before_release_time_{ 0. }, release_elapsed_{ 0. };
  double base_roll_{}, base_pitch_{}, base_yaw_{}, base_roll_rate_{}, base_pitch_rate_{}, base_yaw_rate_{};
  double rotation_threshold_ = 0.0;
  double pos_tolerance_ = 0.0;
  double flipper_cmd_vel_coff_ = 0.0, sus_cmd_vel_coff_ = 0.0;
  double sus_roll_cmd_vel_coff_ = 0.0;
  double sus_upper_pos_{}, sus_lower_pos_{}, flipper_upper_pos_{}, flipper_lower_pos_{};
  bool has_imu_{};
  bool should_release_ = false;
  std::uint32_t last_reset_seq_ = 0;
  std::string imu_name_{};
  std::string chassis_follow_frame_;

  int checking_load_count_ = 0, checking_low_count_ = 0;
  double load_effort_threshold_ = 0., low_effort_threshold_ = 0.;
  double reset_flipper_tolerance_ = 0.05, auto_reset_delay_ = 0.;
  ResetChecker reset_checker_{ ResetChecker::CHECK_LOAD };
  ros::Time auto_reset_detection_time_;
  int consecutive_effort_samples_ = 0;
  bool flippers_deployed_ = false;

  tf2::Quaternion odom2base_q;
  tf2::Transform odom2base;
  Prompt last_prompt_{ Prompt::RESET };
  State suspension_state_{ State::NORMAL };

  realtime_tools::RealtimeBuffer<rm_msgs::ChassisAutoSuspension> cmd_buffer_;
};
}  // namespace rm_chassis_controllers
