#pragma once
#include "seating_step.hpp"
#include "motion_constants.hpp"
#include "fr3_cooperative_control/arm_motion.hpp"
#include <chrono>
#include <stdexcept>

#include <moveit/move_group_interface/move_group_interface.hpp>
#include <rclcpp/rclcpp.hpp>

namespace prism_test {
inline double measuredSeatStep(const rclcpp::Node::SharedPtr & node, double gap,
                               bool first, bool supported) {
  const bool enabled = node->has_parameter("adaptive_seating") &&
                       node->get_parameter("adaptive_seating").as_bool();
  const bool two_step = node->has_parameter("two_step_seating") &&
                        node->get_parameter("two_step_seating").as_bool();
  const double step = seatingStep(gap, first, supported, enabled, two_step);
  if (step > .0005)
    RCLCPP_INFO(node->get_logger(), "ADAPTIVE SEAT: gap=%.4f mm step=%.4f mm", gap*1000, step*1000);
  return step;
}
// Each instance covers one local path computation. Both actors can run concurrently.
struct RouteProfile {
  using Clock=std::chrono::steady_clock;
  Clock::time_point begin=Clock::now(), fine=begin, validated=begin, prepared=begin;
  void report(const rclcpp::Logger & logger,size_t points,bool compact,bool reduced) const {
    const auto elapsed=[](auto a,auto b){return std::chrono::duration<double>(b-a).count();};
    RCLCPP_INFO(logger,"ROUTE PROFILE: points=%zu compact=%d reduced=%d fine=%.6f validate=%.6f buffers=%.6f timing_checks=%.6f",
      points,int(compact),int(reduced),elapsed(begin,fine),elapsed(fine,validated),
      elapsed(validated,prepared),elapsed(prepared,Clock::now()));
  }
};

// Realistic speed profile (opt-in): see motion_constants.hpp.
inline bool realSpeed(const rclcpp::Node::SharedPtr & node) {
  if(!node->has_parameter("real_speed")) node->declare_parameter("real_speed",false);
  return node->get_parameter("real_speed").as_bool();
}

struct CarryLimits {
  bool faster=false;
  bool stage2=false, stage3=false, scale10=false, real=false;
  double transitScale() const {return real ? limits::kRealCarryScale : stage3 ? .12 : scale10 ? .10 : stage2 ? .08 : .06;}
  bool customTransit() const {return real || stage2 || scale10 || stage3;}

  void configure(const rclcpp::Node::SharedPtr & node) {
    if(!node->has_parameter("faster_carry"))
      node->declare_parameter("faster_carry",false);
    faster=node->get_parameter("faster_carry").as_bool();
    if(!node->has_parameter("carry_stage3"))
      node->declare_parameter("carry_stage3",false);
    stage3=node->get_parameter("carry_stage3").as_bool();
    stage2=node->has_parameter("carry_stage2") && node->get_parameter("carry_stage2").as_bool();
    scale10=node->has_parameter("carry_scale_10") && node->get_parameter("carry_scale_10").as_bool();
    real=realSpeed(node);
    if(real) RCLCPP_INFO(node->get_logger(),"REAL SPEED CARRY: scale=%.3f linear=%.2f angular=%.2f",
      limits::kRealCarryScale,limits::kRealCarryLinear,limits::kRealCarryAngular);
    else if(scale10) RCLCPP_INFO(node->get_logger(),"CARRY SCALE 10: scale=0.100 linear=0.25 angular=0.65");
    if(stage2) RCLCPP_INFO(node->get_logger(),"CARRY STAGE 2: scale=0.080 linear=0.25 angular=0.65");
    if(stage3) RCLCPP_INFO(node->get_logger(),"CARRY STAGE 3: scale=0.120 linear=0.30 angular=0.80");
  }

  template<class Motion, class Trajectory>
  void apply(Motion & motion,Trajectory & trajectory,bool transit,const char * label) const {
    // Set both bounds on every path, including the fine approach after transit.
    const double linear=real ? limits::kRealCarryLinear : stage3 ? .30 : (stage2 || scale10) ? .25 : faster ? .15 : .10;
    const double angular=real ? limits::kRealCarryAngular : stage3 ? .80 : (stage2 || scale10) ? .65 : faster ? .40 : .30;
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

// Rehearsal scope: paths planned inside are only checked for geometry
// (collisions, joint margins, corridors, Jacobian) and are never executed, so
// path() may skip trajectory timing. The flag is thread-local: background
// workers that prepare executable trajectories are never affected.
inline bool & rehearsalFlag() {static thread_local bool value=false;return value;}
inline bool rehearsalOnly() {return rehearsalFlag();}
// Timing may move resampled states slightly off the checked fine-path states.
// Paths this close to the 0.05 rad joint-limit margin keep full timing and
// timed-state validation even in a rehearsal.
constexpr double kRehearsalMarginReserve=.06;
class RehearsalScope {
public:
  explicit RehearsalScope(bool enabled):previous_(rehearsalFlag()) {if(enabled) rehearsalFlag()=true;}
  ~RehearsalScope() {rehearsalFlag()=previous_;}
  RehearsalScope(const RehearsalScope &)=delete;
  RehearsalScope & operator=(const RehearsalScope &)=delete;
private:
  bool previous_;
};
inline bool geometryRehearsal(const rclcpp::Node::SharedPtr & node) {
  if(!node->has_parameter("geometry_rehearsal")) node->declare_parameter("geometry_rehearsal",false);
  const bool enabled=node->get_parameter("geometry_rehearsal").as_bool();
  if(enabled) RCLCPP_INFO(node->get_logger(),"GEOMETRY REHEARSAL ENABLED: rehearsal paths are checked without timing");
  return enabled;
}

// Optional two-phase grasp entry: faster outside, normal entry scale for the
// final slow_distance. Disabled by default.
struct TwoSpeedEntry {bool enabled=false;double fast_scale=.10;double slow_distance=.04;};
inline TwoSpeedEntry twoSpeedEntry(const rclcpp::Node::SharedPtr & node) {
  if(!node->has_parameter("two_speed_grasp_entry")) node->declare_parameter("two_speed_grasp_entry",false);
  if(!node->has_parameter("grasp_entry_fast_scale")) node->declare_parameter("grasp_entry_fast_scale",.10);
  if(!node->has_parameter("grasp_entry_slow_distance")) node->declare_parameter("grasp_entry_slow_distance",.04);
  TwoSpeedEntry entry;
  entry.enabled=node->get_parameter("two_speed_grasp_entry").as_bool();
  entry.fast_scale=node->get_parameter("grasp_entry_fast_scale").as_double();
  entry.slow_distance=node->get_parameter("grasp_entry_slow_distance").as_double();
  if(!(entry.fast_scale>0. && entry.fast_scale<=.15 && entry.slow_distance>=.02 && entry.slow_distance<=.10))
    throw std::runtime_error("Invalid two-speed grasp entry parameters");
  if(entry.enabled)
    RCLCPP_INFO(node->get_logger(),"TWO SPEED ENTRY ENABLED: fast_scale=%.3f slow_distance=%.3f m",
      entry.fast_scale,entry.slow_distance);
  return entry;
}

inline bool speedStage1(const rclcpp::Node::SharedPtr & node) {
  if(!node->has_parameter("speed_stage1"))
    node->declare_parameter("speed_stage1",false);
  return node->get_parameter("speed_stage1").as_bool();
}
// Only empty-hand approach, ready and parking plans use MoveGroup planning.
// Fine paths and held-object paths have their own explicit timing.
// adaptive_free_speed: plan with the fast scaling and let ArmMotion slow a
// route down when it passes closer than limits::kFreeFastClearance.
inline void configureFreeMotion(const rclcpp::Node::SharedPtr & node,
                                fr3_cooperative_control::ArmMotion & motion) {
  namespace L=prism_test::limits;
  auto & group=motion.group();
  if(!node->has_parameter("faster_free_motion"))
    node->declare_parameter("faster_free_motion",false);
  if(!node->has_parameter("adaptive_free_speed"))
    node->declare_parameter("adaptive_free_speed",false);
  const bool fast=node->get_parameter("faster_free_motion").as_bool();
  const bool adaptive=node->get_parameter("adaptive_free_speed").as_bool();
  const bool stage1=speedStage1(node);
  // Open-space scaling: speed_stage1 (combined profile) > faster_free_motion /
  // adaptive > the original slow scaling. With adaptive_free_speed every route
  // that passes closer than kFreeFastClearance falls back to the slow scaling,
  // whichever open-space scaling is selected.
  double velocity=stage1 ? L::kFreeStage1Velocity : ((fast || adaptive) ? L::kFreeFastVelocity : L::kFreeSlowVelocity);
  double acceleration=stage1 ? L::kFreeStage1Acceleration : ((fast || adaptive) ? L::kFreeFastAcceleration : L::kFreeSlowAcceleration);
  if(realSpeed(node)) {velocity=L::kRealFreeVelocity;acceleration=L::kRealFreeAcceleration;}
  const bool adapting=adaptive;
  motion.setAdaptiveFreeSpeed(adapting,L::kFreeSlowVelocity,L::kFreeSlowAcceleration,L::kFreeFastClearance);
  const bool partial=adapting && node->has_parameter("partial_free_speed") && node->get_parameter("partial_free_speed").as_bool();
  motion.setPartialFreeSpeed(partial);
  group.setMaxVelocityScalingFactor(velocity);
  group.setMaxAccelerationScalingFactor(acceleration);
  RCLCPP_INFO(node->get_logger(),"FREE MOTION: group=%s velocity=%.2f acceleration=%.2f%s",
              group.getName().c_str(),velocity,acceleration,
              adapting ? " (adaptive: 0.15/0.10 when clearance < 0.05 m)" : "");
}
}
