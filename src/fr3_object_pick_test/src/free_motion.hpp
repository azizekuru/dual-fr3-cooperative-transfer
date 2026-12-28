#pragma once

#include <moveit/move_group_interface/move_group_interface.hpp>
#include <rclcpp/rclcpp.hpp>

namespace prism_test {
struct CarryLimits {
  bool faster=false;

  void configure(const rclcpp::Node::SharedPtr & node) {
    if(!node->has_parameter("faster_carry"))
      node->declare_parameter("faster_carry",false);
    faster=node->get_parameter("faster_carry").as_bool();
  }

  template<class Motion, class Trajectory>
  void apply(Motion & motion,Trajectory & trajectory,bool transit,const char * label) const {
    // Set both bounds on every path, including the fine approach after transit.
    const bool boost=faster && transit;
    motion.setCarryLinearLimit(boost ? .15 : .10);
    motion.limitTcpAngularSpeed(trajectory,boost ? .40 : .30,label);
  }
};

inline bool speedStage1(const rclcpp::Node::SharedPtr & node) {
  if(!node->has_parameter("speed_stage1"))
    node->declare_parameter("speed_stage1",false);
  return node->get_parameter("speed_stage1").as_bool();
}
// Only empty-hand approach, ready and parking plans use MoveGroup planning.
// Fine paths and held-object paths have their own explicit timing.
inline void configureFreeMotion(const rclcpp::Node::SharedPtr & node,
                                moveit::planning_interface::MoveGroupInterface & group) {
  if(!node->has_parameter("faster_free_motion"))
    node->declare_parameter("faster_free_motion",false);
  const bool fast=node->get_parameter("faster_free_motion").as_bool();
  const bool stage1=speedStage1(node);
  const double velocity=stage1 ? .45 : (fast ? .30 : .15);
  const double acceleration=stage1 ? .30 : (fast ? .20 : .10);
  group.setMaxVelocityScalingFactor(velocity);
  group.setMaxAccelerationScalingFactor(acceleration);
  RCLCPP_INFO(node->get_logger(),"FREE MOTION: group=%s velocity=%.2f acceleration=%.2f",
              group.getName().c_str(),velocity,acceleration);
}
}
