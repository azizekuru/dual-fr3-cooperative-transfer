// One arm's MoveIt motion toolbox: planning-scene helpers, collision-checked fine Cartesian
// paths, TOTG timing with retries, settle checks and plan/execute loops.
#pragma once

#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <eigen_stl_containers/eigen_stl_vector_container.h>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <moveit_msgs/msg/planning_scene.hpp>
#include <rclcpp/rclcpp.hpp>

#include "fr3_cooperative_control/common.hpp"
#include "fr3_cooperative_control/object_binding.hpp"

namespace fr3_cooperative_control
{

using Group = moveit::planning_interface::MoveGroupInterface;

// Per-arm motion thresholds (kept exactly as each arm was validated with).
struct MotionProfile
{
  double fine_scale_threshold = 0.01;  // linear(): scale <= this uses the fine path
  double coarse_position_tolerance = 0.003;  // timed endpoint error, coarse path
  double coarse_angle_tolerance = 0.025;
  double fine_angle_tolerance = 0.025;
};

enum class LinearMode
{
  normal,         // fine path only for slow scales (profile threshold)
  precise,        // always the fine path
  pickup,         // fine path + joint margin >= 0.05 rad on every waypoint
  shelf_descent,  // like normal; if TOTG fails, validated quintic-segment timing fallback
};

struct PlanOptions
{
  int attempts = 3;
  bool clamp_start = false;     // clamp tiny artificial-bound excursions of the start state
  bool log_attempts = false;
  // Collect up to this many accepted plans and execute the shortest (OMPL is randomised;
  // the first accepted route can be much longer than necessary).
  int best_of = 1;
  // Selection cost among the accepted plans (default: planned duration). E.g. the duration
  // after the carry turn-rate cap, so routes with needless wrist rotation lose.
  std::function<double(const Group::Plan &)> cost;
};

class ArmMotion
{
public:
  using Accept = std::function<bool(const Group::Plan &)>;
  using Run = std::function<void(const Group::Plan &)>;

  ArmMotion(rclcpp::Node::SharedPtr node, const ArmNames & names, MotionProfile profile,
    std::function<void()> before_plan = nullptr, std::function<void()> before_execute = nullptr);

  // Create the MoveGroupInterface/PlanningSceneInterface (after the controllers are active).
  void connect();
  Group & group() {return *group_;}
  moveit::planning_interface::PlanningSceneInterface & scene() {return *scene_;}
  const ArmNames & names() const {return names_;}
  const std::string & tcp() const {return names_.tcp;}

  // Planning scene snapshot from move_group, for local planning/collision probes.
  moveit_msgs::msg::PlanningScene sceneSnapshot();
  // Planning while another motion still brings an arm to a known final pose:
  // snapshots report these joints for that group instead of the measured ones.
  // Only for planning; clear it (and verify the arm is there) before executing.
  void assumeJoints(const std::string & group, const std::vector<double> & joints);
  void clearAssumedJoints() {assumed_.clear();}
  bool assumingJoints() const {return !assumed_.empty();}
  moveit::core::GroupStateValidityCallbackFn collisionCheck(
    const planning_scene::PlanningScene & scene, double min_joint_margin = -1.0);
  // 0.1 mm steps, every step collision-checked, joint jumps < 0.02 rad, optional joint margin.
  bool checkedFinePath(const planning_scene::PlanningScene & scene, moveit::core::RobotState state,
    const Pose & target, std::vector<moveit::core::RobotStatePtr> & path,
    double min_joint_margin = -1.0, bool report = false);
  bool timeWithRetry(robot_trajectory::RobotTrajectory & trajectory, double scale, bool fine);
  // min_joint_margin >= 0 forces the fine path and requires that margin on every waypoint.
  void linear(const Pose & target, double scale = 0.1, LinearMode mode = LinearMode::normal,
    double min_joint_margin = -1.0);
  // Joints still for 3 x 100 ms and TCP within tolerance; optional small pickup correction.
  void waitAt(const Pose * target, double position_tolerance = 0.003,
    double angle_tolerance = 0.025, bool allow_pickup_correction = false);
  // Clamp start-state excursions <= 0.005 rad beyond the planning bounds (joint5 limits).
  void setClampedStartState();
  void executePlan(const PlanOptions & options, const Accept & accept = nullptr,
    const Run & run = nullptr);
  // Adaptive free-motion speed. When enabled, free routes are planned with the
  // fast scaling; adaptFreeSpeed() measures the route's smallest clearance to
  // the world and to the rest of the robot (other arm) and retimes the whole
  // route with the slow scaling when it comes closer than fast_clearance.
  // Geometry is unchanged. executePlan() applies it to every candidate.
  void setAdaptiveFreeSpeed(bool enabled, double slow_velocity, double slow_acceleration,
    double fast_clearance);
  bool adaptiveFreeSpeed() const {return adaptive_free_speed_;}
  // Partial adaptive speed: instead of retiming the whole route, stretch time
  // only around the waypoints closer than fast_clearance, with smooth ramps so
  // the arm never stops. Falls back to the whole-route slow timing when the
  // stretched timing would accelerate harder than the fast timing did.
  void setPartialFreeSpeed(bool enabled) {partial_free_speed_ = enabled;}
  void adaptFreeSpeed(Group::Plan & plan);

  // Planning-scene box (world object, attached copy, allowed collisions).
  void addBox(const Pose & box, double size);
  void syncHeldBox(const Pose & box, const Pose & tcp, double size);
  void attachBox();
  void detachBox();
  // Set box-vs-link allowed collisions; links not listed keep their current entry.
  void setBoxCollisions(const std::vector<std::pair<std::string, bool>> & entries);

  // Carry limit: if the TCP turns faster than max_angular_speed (rad/s) anywhere on a timed
  // trajectory, stretch its timing uniformly so that the peak equals the limit (velocities
  // /k, accelerations /k^2). In Gazebo the held box slips about the finger contact line once
  // the hand turns faster than ~0.9 rad/s (30 N) - a contact-solver artefact, not physics.
  // Returns the applied stretch factor (1 = unchanged).
  double limitTcpAngularSpeed(moveit_msgs::msg::RobotTrajectory & trajectory,
    double max_angular_speed, const std::string & label);
  // Also cap the TCP linear speed (m/s, <= 0: none) in the same stretch: the held box rocked
  // 5.8 deg in the right grasp when a direct carry reached 0.44 m/s.
  void setCarryLinearLimit(double max_linear_speed) {max_linear_speed_ = max_linear_speed;}
  // Stretch factor limitTcpAngularSpeed would apply (>= 1), and the peak TCP turn rate.
  double angularStretch(const moveit_msgs::msg::RobotTrajectory & trajectory,
    double max_angular_speed, double * peak = nullptr);

  // Execution time of a timed plan after the carry turn-rate cap (= planned duration when the
  // hand never turns faster than max_angular_speed; max_angular_speed <= 0: no cap).
  double effectiveDuration(const Group::Plan & plan, double max_angular_speed);
  // IK for a target pose, shared by both arms: up to 16 seeds (current, near-current, random),
  // full-state collision check (held box included) and `margin` joint margin; the valid
  // posture closest to the current joints (smallest largest-joint change) - the least
  // reconfiguration. Logs the reasons when no posture is valid.
  // `accept` (optional) is called with the IK scene for every valid posture; only accepted
  // postures count (e.g. "the following carry path is feasible from here").
  using IkAccept = std::function<bool(const std::shared_ptr<planning_scene::PlanningScene> &,
      const moveit::core::RobotState &)>;
  bool closestIk(const Pose & target, double margin, std::vector<double> & best,
    double & best_change, const std::string & label, const IkAccept & accept = nullptr);
  // The same search, but every distinct accepted posture (joints, largest single-joint change
  // from the current posture), closest first. Callers try them in order before a fallback:
  // the closest posture alone can have no acceptable route to it.
  struct IkPosture
  {
    std::vector<double> joints;
    double change;
  };
  std::vector<IkPosture> validIks(const Pose & target, double margin, const std::string & label,
    const IkAccept & accept = nullptr);
  // How many of those postures (closest first) a carry tries before its fallback.
  static constexpr size_t kPostureTries = 3;

  // Rehearsal shared by both arms (planning only): from `start`, the carried Cartesian path
  // `carried` (TCP poses, 2 mm steps) with the held box, then `free` (TCP poses) after the
  // release with the box left behind. Every step: full-state collision check (held box
  // included), joint margin >= `margin`, no IK branch jump (<= 0.05 rad per 2 mm step).
  // `grasp_box` set: the box is still a world object (pick) - it is attached at the grasp for
  // the carried part. Otherwise the start state already carries it (attached in the scene).
  // Returns false with the failing stage in `why`.
  bool probeCarryPath(const std::shared_ptr<planning_scene::PlanningScene> & scene,
    const moveit::core::RobotState & start, const Pose * grasp_box, double box_size,
    const EigenSTL::vector_Isometry3d & carried, const EigenSTL::vector_Isometry3d & free,
    double margin, std::string & why);

  // Diagnosis: the smallest distance along a plan between this arm (its links and the held box)
  // and everything else (world objects such as the box on the pedestal, and the fixed cell parts:
  // table, pedestal, racks, neighbour cubes, the other arm), with the closest pair.
  void reportClearance(const Group::Plan & plan, const std::string & label);

  // Refuse to start from an invalid measured posture (outside a joint bound by > 4 mrad, or in
  // collision): logs the joints and colliding pairs and throws with a clear message. Gazebo
  // sometimes starts with an arm collapsed before its controller holds it.
  void checkStartState(const std::string & label);

  // Duration of a timed plan (seconds).
  static double planDuration(const Group::Plan & plan);
  static double jointLimitMargin(
    const moveit::core::RobotState & state, const moveit::core::JointModelGroup * group);
  // Largest joint change between consecutive waypoints. A Cartesian interpolation whose IK
  // switches configuration to avoid a collision still "completes", but with a jump.
  static double maxJointJump(
    const std::vector<moveit::core::RobotStatePtr> & path,
    const moveit::core::JointModelGroup * group);

private:
  void finePath(const Pose & target, robot_trajectory::RobotTrajectory & trajectory,
    double min_joint_margin);
  void diagnoseFineStop(const planning_scene::PlanningScene & scene,
    const moveit::core::RobotState & last, const Pose & target, double min_joint_margin);
  robot_trajectory::RobotTrajectory timeShelfDescent(
    const robot_trajectory::RobotTrajectory & raw, double scale);

  rclcpp::Node::SharedPtr node_;
  ObjectBinding object_binding_;
  ArmNames names_;
  MotionProfile profile_;
  double max_linear_speed_ = 0.0, last_peak_linear_ = 0.0;
  std::function<void()> before_plan_, before_execute_;
  bool adaptive_free_speed_ = false;
  bool partial_free_speed_ = false;
  bool stretchNearObstacles(Group::Plan & plan, const std::vector<double> & clearance, double slow_s);
  std::vector<std::pair<std::string, double>> assumed_;
  double slow_velocity_ = 0.15, slow_acceleration_ = 0.10, fast_clearance_ = 0.05;
  std::unique_ptr<Group> group_;
  std::unique_ptr<moveit::planning_interface::PlanningSceneInterface> scene_;
};

}  // namespace fr3_cooperative_control
