#pragma once

#include <moveit/move_group_interface/move_group_interface.hpp>
#include <rclcpp/rclcpp.hpp>

namespace prism_test {
struct CarryLimits {
  bool faster=false;
  bool stage2=false, stage3=false, scale10=false;
  double transitScale() const {return stage3 ? .12 : scale10 ? .10 : stage2 ? .08 : .06;}
  bool customTransit() const {return stage2 || scale10 || stage3;}

  void configure(const rclcpp::Node::SharedPtr & node) {
    if(!node->has_parameter("faster_carry"))
      node->declare_parameter("faster_carry",false);
    faster=node->get_parameter("faster_carry").as_bool();
    if(!node->has_parameter("carry_stage3"))
      node->declare_parameter("carry_stage3",false);
    stage3=node->get_parameter("carry_stage3").as_bool();
    stage2=node->has_parameter("carry_stage2") && node->get_parameter("carry_stage2").as_bool();
    scale10=node->has_parameter("carry_scale_10") && node->get_parameter("carry_scale_10").as_bool();
    if(scale10) RCLCPP_INFO(node->get_logger(),"CARRY SCALE 10: scale=0.100 linear=0.25 angular=0.65");
    if(stage2) RCLCPP_INFO(node->get_logger(),"CARRY STAGE 2: scale=0.080 linear=0.25 angular=0.65");
    if(stage3) RCLCPP_INFO(node->get_logger(),"CARRY STAGE 3: scale=0.120 linear=0.30 angular=0.80");
  }

  template<class Motion, class Trajectory>
  void apply(Motion & motion,Trajectory & trajectory,bool transit,const char * label) const {
    // Set both bounds on every path, including the fine approach after transit.
    const double linear=stage3 ? .30 : (stage2 || scale10) ? .25 : faster ? .15 : .10;
    const double angular=stage3 ? .80 : (stage2 || scale10) ? .65 : faster ? .40 : .30;
    motion.setCarryLinearLimit(transit ? linear : .10);
    motion.limitTcpAngularSpeed(trajectory,transit ? angular : .30,label);
  }
};

inline double pickLiftScale(const rclcpp::Node::SharedPtr & node) {
  return node->has_parameter("faster_pick_lift") &&
    node->get_parameter("faster_pick_lift").as_bool() ? .030 : .020;
}

inline double graspEntryScale(const rclcpp::Node::SharedPtr & node) {
  return node->has_parameter("faster_grasp_entry") &&
    node->get_parameter("faster_grasp_entry").as_bool() ? .045 : .030;
}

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
