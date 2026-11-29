// Franka hand of one arm: both fingers commanded together (gz-sim does not enforce the URDF
// finger mimic, so each finger has its own GripperCommand controller) plus measured fingers.
#pragma once

#include <array>
#include <mutex>

#include <control_msgs/action/gripper_command.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "fr3_cooperative_control/common.hpp"

namespace fr3_cooperative_control
{

// Per-finger grasp target for the 40 mm box (20 mm half width). Both fingers push with their
// effort limit until one reaches its target, so the box can shift by (20 mm - target) toward one
// finger: 18 mm allowed the measured 2 mm offset, 19.5 mm bounds it at 0.5 mm.
constexpr double kGraspTarget = 0.0195;
constexpr double kSeatRelax = 0.0198;  // light hold before placing (box stays clamped)

class Gripper
{
public:
  using Action = control_msgs::action::GripperCommand;
  Gripper(rclcpp::Node::SharedPtr node, const ArmNames & names);

  bool waitForServer(std::chrono::seconds timeout);
  // grasp=true: closing on the box (a box-stalled abort is success; each finger 18.5-22 mm).
  // grasp=false: each finger must reach `position` within 1 mm.
  void command(double position, bool grasp);
  // Latest measured finger positions (m) and efforts (N, as reported by Gazebo), for diagnosis.
  std::array<double, 4> fingerState();

private:
  rclcpp::Node::SharedPtr node_;
  ArmNames names_;
  std::array<rclcpp_action::Client<Action>::SharedPtr, 2> clients_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_;
  std::mutex mutex_;
  std::array<double, 2> fingers_{}, efforts_{};
  std::array<Wall::time_point, 2> received_{};
};

}  // namespace fr3_cooperative_control
