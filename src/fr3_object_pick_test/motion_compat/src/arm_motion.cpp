#include "fr3_cooperative_control/arm_motion.hpp"

#include <random>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <thread>

#include <Eigen/SVD>
#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <moveit/collision_detection/collision_common.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <moveit/robot_state/cartesian_interpolator.hpp>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

namespace fr3_cooperative_control
{
using namespace std::chrono_literals;

ArmMotion::ArmMotion(rclcpp::Node::SharedPtr node, const ArmNames & names, MotionProfile profile,
  std::function<void()> before_plan, std::function<void()> before_execute)
: node_(std::move(node)), names_(names), profile_(profile),
  before_plan_(std::move(before_plan)), before_execute_(std::move(before_execute))
{
  object_binding_=objectBindingFromNode(node_);
}

void ArmMotion::connect()
{
  group_ = std::make_unique<Group>(node_, names_.group);
  scene_ = std::make_unique<moveit::planning_interface::PlanningSceneInterface>();
}

double ArmMotion::jointLimitMargin(
  const moveit::core::RobotState & state, const moveit::core::JointModelGroup * group)
{
  double margin = std::numeric_limits<double>::infinity();
  for (const auto & name : group->getVariableNames()) {
    // joint5's planning bound (+/-2.60 rad, fr3_moveit_params.py) is an artificial limit kept
    // 0.276 rad inside its physical stop (+/-2.876 rad); it is enforced by satisfiesBounds and
    // needs no extra margin. The margin protects the physical limits of the other joints.
    if (name.size() >= 7 && name.compare(name.size() - 7, 7, "_joint5") == 0) {continue;}
    const auto & bounds = state.getRobotModel()->getVariableBounds(name);
    const double position = state.getVariablePosition(name);
    margin = std::min({margin, position - bounds.min_position_, bounds.max_position_ - position});
  }
  return margin;
}

double ArmMotion::maxJointJump(
  const std::vector<moveit::core::RobotStatePtr> & path,
  const moveit::core::JointModelGroup * group)
{
  double jump = 0.0;
  for (size_t i = 1; i < path.size(); ++i) {
    for (const auto & name : group->getVariableNames()) {
      jump = std::max(jump,
        std::abs(path[i]->getVariablePosition(name) - path[i - 1]->getVariablePosition(name)));
    }
  }
  return jump;
}

moveit_msgs::msg::PlanningScene ArmMotion::sceneSnapshot()
{
  auto client = node_->create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene");
  require(client->wait_for_service(3s), "Fine path planning scene unavailable");
  auto request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
  using Components = moveit_msgs::msg::PlanningSceneComponents;
  request->components.components = Components::SCENE_SETTINGS | Components::ROBOT_STATE |
    Components::ROBOT_STATE_ATTACHED_OBJECTS | Components::WORLD_OBJECT_GEOMETRY |
    Components::OCTOMAP | Components::TRANSFORMS | Components::ALLOWED_COLLISION_MATRIX |
    Components::LINK_PADDING_AND_SCALING;
  auto future = client->async_send_request(request);
  require(future.wait_for(5s) == std::future_status::ready, "Fine planning scene timed out");
  auto scene = future.get()->scene;
  auto & joints = scene.robot_state.joint_state;
  for (const auto & [name, value] : assumed_) {
    const auto it = std::find(joints.name.begin(), joints.name.end(), name);
    require(it != joints.name.end() &&
      static_cast<size_t>(std::distance(joints.name.begin(), it)) < joints.position.size(),
      "Assumed joint missing from planning scene: " + name);
    joints.position[std::distance(joints.name.begin(), it)] = value;
  }
  return scene;
}

void ArmMotion::assumeJoints(const std::string & group, const std::vector<double> & joints)
{
  const auto * model = group_->getRobotModel()->getJointModelGroup(group);
  require(model && model->getVariableNames().size() == joints.size(), "Invalid assumed joints for " + group);
  assumed_.clear();
  for (size_t i = 0; i < joints.size(); ++i) {assumed_.emplace_back(model->getVariableNames()[i], joints[i]);}
}

moveit::core::GroupStateValidityCallbackFn ArmMotion::collisionCheck(
  const planning_scene::PlanningScene & scene, double min_joint_margin)
{
  const std::string group = names_.group;
  return [&scene, group, min_joint_margin](moveit::core::RobotState * candidate,
           const moveit::core::JointModelGroup * joints, const double * values) {
           candidate->setJointGroupPositions(joints, values);
           candidate->update();
           return candidate->satisfiesBounds(joints) &&
                  (min_joint_margin < 0 || jointLimitMargin(*candidate, joints) >= min_joint_margin) &&
                  !scene.isStateColliding(*candidate, group);
         };
}

bool ArmMotion::checkedFinePath(
  const planning_scene::PlanningScene & scene, moveit::core::RobotState state,
  const Pose & target, std::vector<moveit::core::RobotStatePtr> & path,
  double min_joint_margin, bool report)
{
  const auto * group = state.getJointModelGroup(names_.group);
  const moveit::core::RobotState start = state;
  if (min_joint_margin >= 0 && jointLimitMargin(state, group) < min_joint_margin) {return false;}
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.translation() = point(target);
  transform.linear() = rotation(target).toRotationMatrix();
  const double fraction = moveit::core::CartesianInterpolator::computeCartesianPath(
    &state, group, path, state.getLinkModel(names_.tcp), transform, true,
    moveit::core::MaxEEFStep(0.0001), moveit::core::CartesianPrecision{0.00001, 0.0001, 0.00001},
    collisionCheck(scene, min_joint_margin), kinematics::KinematicsQueryOptions());
  if (fraction < 0.999 || path.size() < 2) {
    if (report) {
      RCLCPP_WARN(node_->get_logger(),
        "FINE PATH INCOMPLETE: checked=%.2f%% points=%zu", 100.0 * fraction, path.size());
      diagnoseFineStop(scene, path.empty() ? start : *path.back(), target, min_joint_margin);
    }
    return false;
  }
  for (size_t i = 1; i < path.size(); ++i) {
    for (const auto & name : group->getVariableNames()) {
      const double jump = std::abs(path[i]->getVariablePosition(name) -
        path[i - 1]->getVariablePosition(name));
      if (jump >= 0.02) {
        if (report) {
          RCLCPP_WARN(node_->get_logger(),
            "FINE PATH JOINT JUMP: joint=%s point=%zu delta=%.6f rad limit=0.020000 rad",
            name.c_str(), i, jump);
        }
        return false;
      }
    }
  }
  return true;
}

// Why a fine path stopped: try the next 0.5 mm step from the last valid state without checks,
// then report IK failure, the joint closest to its limit, colliding pairs or a jump, and the
// Jacobian's smallest singular value there (near 0 = near a singularity: some Cartesian
// direction needs very large joint motion).
void ArmMotion::diagnoseFineStop(const planning_scene::PlanningScene & scene,
  const moveit::core::RobotState & last_state, const Pose & target, double min_joint_margin)
{
  // The state handed in may have stale link transforms (e.g. the start copy or the last
  // interpolated waypoint); reading them trips MoveIt's checkLinkTransforms() assertion.
  moveit::core::RobotState last(last_state);
  last.update();
  const auto * group = last.getJointModelGroup(names_.group);
  const auto * tcp_link = last.getLinkModel(names_.tcp);
  const Eigen::Isometry3d from = last.getGlobalLinkTransform(tcp_link);
  const double distance = (point(target) - from.translation()).norm();
  const double s = std::min(1.0, 0.0005 / std::max(distance, 1e-6));
  Eigen::Isometry3d next = Eigen::Isometry3d::Identity();
  next.translation() = from.translation() + s * (point(target) - from.translation());
  next.linear() = Eigen::Quaterniond(from.rotation()).slerp(s, rotation(target)).toRotationMatrix();
  Eigen::MatrixXd jacobian;
  double min_singular = -1;
  if (last.getJacobian(group, tcp_link, Eigen::Vector3d::Zero(), jacobian)) {
    min_singular = Eigen::JacobiSVD<Eigen::MatrixXd>(jacobian).singularValues().minCoeff();
  }
  std::string closest;double closest_margin = std::numeric_limits<double>::infinity();
  auto worst_joint = [&](const moveit::core::RobotState & st) {
      closest_margin = std::numeric_limits<double>::infinity();
      for (const auto & name : group->getVariableNames()) {
        if (name.size() >= 7 && name.compare(name.size() - 7, 7, "_joint5") == 0) {continue;}
        const auto & b = st.getRobotModel()->getVariableBounds(name);
        const double q = st.getVariablePosition(name);
        const double m = std::min(q - b.min_position_, b.max_position_ - q);
        if (m < closest_margin) {closest_margin = m;closest = name;}
      }
    };
  moveit::core::RobotState probe(last);
  std::string reason;
  if (!probe.setFromIK(group, next, names_.tcp, 0.05)) {
    reason = "IK has no solution for the next step";
  } else {
    probe.update();
    worst_joint(probe);
    double jump = 0;
    for (const auto & name : group->getVariableNames()) {
      jump = std::max(jump, std::abs(probe.getVariablePosition(name) - last.getVariablePosition(name)));
    }
    collision_detection::CollisionRequest request;request.contacts = true;request.max_contacts = 5;
    request.group_name = names_.group;
    collision_detection::CollisionResult result;
    scene.checkCollision(request, result, probe);
    std::string pairs;
    for (const auto & [pair, contacts] : result.contacts) {pairs += " [" + pair.first + " <-> " + pair.second + "]";}
    char text[256];
    std::snprintf(text, sizeof(text), "next step: joint margin %.3f rad (%s, required %.3f), "
      "jump %.4f rad (limit 0.02), colliding=%d%s", closest_margin, closest.c_str(),
      min_joint_margin, jump, result.collision, pairs.c_str());
    reason = text;
  }
  RCLCPP_WARN(node_->get_logger(),
    "FINE PATH STOP: tcp=(%.3f, %.3f, %.3f), %.1f mm to go; %s; Jacobian min singular value %.4f",
    from.translation().x(), from.translation().y(), from.translation().z(), distance * 1000,
    reason.c_str(), min_singular);
}

void ArmMotion::finePath(
  const Pose & target, robot_trajectory::RobotTrajectory & trajectory, double min_joint_margin)
{
  planning_scene::PlanningScene scene(group_->getRobotModel());
  require(scene.setPlanningSceneMsg(sceneSnapshot()), "Fine planning scene import failed");
  std::vector<moveit::core::RobotStatePtr> path;
  if (!checkedFinePath(scene, scene.getCurrentState(), target, path, min_joint_margin, true)) {
    throw FinePathRejected("Incomplete collision-checked fine path, joint margin or jump");
  }
  for (const auto & waypoint : path) {trajectory.addSuffixWayPoint(*waypoint, 0.0);}
}

// TOTG occasionally fails numerically ("Negative path velocity") on dense fine
// paths. Retry the same geometric path with slightly different TOTG parameters;
// the endpoint/precision checks after timing still apply unchanged.
bool ArmMotion::timeWithRetry(
  robot_trajectory::RobotTrajectory & trajectory, double scale, bool fine)
{
  const robot_trajectory::RobotTrajectory original(trajectory, true);
  const double tolerance = fine ? 0.00001 : 0.001, dt = fine ? 0.005 : 0.01,
    angle = fine ? 0.000001 : 0.0001;
  const std::array<std::array<double, 3>, 3> variants{{
    {tolerance, dt, angle}, {2 * tolerance, dt, 10 * angle}, {0.5 * tolerance, 0.5 * dt, angle}}};
  for (size_t i = 0; i < variants.size(); ++i) {
    if (i > 0) {
      trajectory = robot_trajectory::RobotTrajectory(original, true);
      RCLCPP_WARN(node_->get_logger(), "TIMING RETRY %zu/%zu: TOTG failed, retrying with "
        "tolerance=%.6f dt=%.4f", i, variants.size() - 1, variants[i][0], variants[i][1]);
    }
    trajectory_processing::TimeOptimalTrajectoryGeneration timing(
      variants[i][0], variants[i][1], variants[i][2]);
    if (timing.computeTimeStamps(trajectory, speed(scale), speed(scale))) {return true;}
  }
  trajectory = robot_trajectory::RobotTrajectory(original, true);
  return false;
}

robot_trajectory::RobotTrajectory ArmMotion::timeShelfDescent(
  const robot_trajectory::RobotTrajectory & raw, double scale)
{
  planning_scene::PlanningScene scene(group_->getRobotModel());
  require(scene.setPlanningSceneMsg(sceneSnapshot()), "Timing fallback scene import failed");
  const auto * group = raw.getGroup();
  const auto & names = group->getVariableNames();
  auto waypoint = raw.getFirstWayPoint();
  const Eigen::Isometry3d start = waypoint.getGlobalLinkTransform(names_.tcp);
  const Eigen::Isometry3d end = raw.getLastWayPoint().getGlobalLinkTransform(names_.tcp);
  const Eigen::Vector3d direction = end.translation() - start.translation();
  require(direction.squaredNorm() > 0, "Timing fallback requires a nonzero descent");
  const Eigen::Quaterniond start_angle(start.rotation()), end_angle(end.rotation());
  for (const auto & name : names) {
    waypoint.setVariableVelocity(name, 0);
    waypoint.setVariableAcceleration(name, 0);
  }
  robot_trajectory::RobotTrajectory timed(group_->getRobotModel(), group);
  timed.addSuffixWayPoint(waypoint, 0);

  // With zero endpoint derivatives, the controller's quintic spline traverses
  // each joint-space segment monotonically. Bound its peak derivatives.
  constexpr double peak_velocity = 1.875;
  constexpr double peak_acceleration = 5.773502691896258;
  constexpr size_t stride = 20;
  const size_t last = raw.getWayPointCount() - 1;
  for (size_t from = 0; from < last; ) {
    const size_t to = std::min(from + stride, last);
    const auto & a = raw.getWayPoint(from);
    const auto & b = raw.getWayPoint(to);
    double duration = 0.02;
    double max_delta = 0;
    for (const auto & name : names) {
      const auto & limits = raw.getRobotModel()->getVariableBounds(name);
      const double velocity =
        std::min(-limits.min_velocity_, limits.max_velocity_) * speed(scale);
      const double acceleration =
        std::min(-limits.min_acceleration_, limits.max_acceleration_) * speed(scale);
      require(limits.velocity_bounded_ && limits.acceleration_bounded_ &&
        velocity > 0 && acceleration > 0, "Missing joint limits for shelf timing fallback");
      const double delta = std::abs(b.getVariablePosition(name) - a.getVariablePosition(name));
      max_delta = std::max(max_delta, delta);
      duration = std::max({duration, peak_velocity * delta / velocity,
            std::sqrt(peak_acceleration * delta / acceleration)});
    }
    const int samples = std::max(1, static_cast<int>(std::ceil(max_delta / 0.001)));
    for (int sample = 0; sample <= samples; ++sample) {
      a.interpolate(b, static_cast<double>(sample) / samples, waypoint);
      waypoint.update();
      const auto & tcp = waypoint.getGlobalLinkTransform(names_.tcp);
      const double ratio = std::clamp(
        (tcp.translation() - start.translation()).dot(direction) / direction.squaredNorm(),
        0.0, 1.0);
      const Eigen::Vector3d expected = start.translation() + ratio * direction;
      require((tcp.translation() - expected).norm() < 0.00025 &&
        Eigen::Quaterniond(tcp.rotation()).angularDistance(start_angle.slerp(ratio, end_angle)) <
        0.0015, "Shelf timing fallback deviates from Cartesian descent");
      require(waypoint.satisfiesBounds(group) && !scene.isStateColliding(waypoint, names_.group),
        "Shelf timing fallback is not collision-free");
    }
    for (const auto & name : names) {
      waypoint.setVariableVelocity(name, 0);
      waypoint.setVariableAcceleration(name, 0);
    }
    timed.addSuffixWayPoint(waypoint, 1.05 * duration);
    from = to;
  }
  RCLCPP_INFO(node_->get_logger(), "SHELF DESCENT FALLBACK TIMED: points=%zu duration=%.3f s",
    timed.getWayPointCount(), timed.getDuration());
  return timed;
}

void ArmMotion::linear(
  const Pose & target, double scale, LinearMode mode, double min_joint_margin)
{
  if (before_plan_) {before_plan_();}
  group_->setStartStateToCurrentState();moveit_msgs::msg::RobotTrajectory msg;
  auto state = group_->getCurrentState(2.0);
  require(static_cast<bool>(state), "No trajectory state");
  robot_trajectory::RobotTrajectory trajectory(group_->getRobotModel(), names_.group);
  const bool pickup = mode == LinearMode::pickup;
  const double margin = std::max(pickup ? 0.05 : -1.0, min_joint_margin);
  const bool fine = margin >= 0 || mode == LinearMode::precise ||
    scale <= profile_.fine_scale_threshold;
  if (fine) {finePath(target, trajectory, margin);} else {
    const double fraction = group_->computeCartesianPath({target}, 0.002, msg, true);
    if (fraction < 0.999) {
      moveit_msgs::msg::RobotTrajectory probe;
      const double unchecked = group_->computeCartesianPath({target}, 0.002, probe, false);
      RCLCPP_ERROR(node_->get_logger(),
        "CARTESIAN DIAG: checked=%.3f unchecked=%.3f (probe not executed)", fraction, unchecked);
      throw std::runtime_error("Incomplete collision-checked Cartesian path");
    }
    trajectory.setRobotTrajectoryMsg(*state, msg);
  }
  if (fine) {
    const auto raw = trajectory.getLastWayPoint().getGlobalLinkTransform(names_.tcp);
    RCLCPP_INFO(node_->get_logger(), "RAW FINE ENDPOINT: error=%.4f mm",
      1000 * (raw.translation() - point(target)).norm());
  }
  std::optional<robot_trajectory::RobotTrajectory> raw;
  if (mode == LinearMode::shelf_descent) {raw.emplace(trajectory, true);}
  if (!timeWithRetry(trajectory, scale, fine)) {
    require(raw.has_value(), "Trajectory timing failed");
    RCLCPP_WARN(node_->get_logger(), "SHELF DESCENT TIMING FALLBACK: validating saved path");
    trajectory = timeShelfDescent(*raw, scale);
  }
  const auto endpoint = trajectory.getLastWayPoint().getGlobalLinkTransform(names_.tcp);
  const double error = (endpoint.translation() - point(target)).norm();
  const double angle = Eigen::Quaterniond(endpoint.rotation()).angularDistance(rotation(target));
  RCLCPP_INFO(node_->get_logger(), "TIMED ENDPOINT: error=%.3f mm angle=%.4f rad",
    error * 1000, angle);
  require(error < (fine ? 0.00005 : profile_.coarse_position_tolerance) &&
    angle < (fine ? profile_.fine_angle_tolerance : profile_.coarse_angle_tolerance),
    "Timed endpoint diverged from target");
  for (const auto & name : state->getJointModelGroup(names_.group)->getVariableNames()) {
    RCLCPP_INFO(node_->get_logger(), "TIMED JOINT %s target=%.6f", name.c_str(),
      trajectory.getLastWayPoint().getVariablePosition(name));
  }
  trajectory.getRobotTrajectoryMsg(msg);
  if (before_execute_) {before_execute_();}
  require(group_->execute(msg) == moveit::core::MoveItErrorCode::SUCCESS,
    "Cartesian execution failed");
}

void ArmMotion::waitAt(
  const Pose * target, double position_tolerance, double angle_tolerance,
  bool allow_pickup_correction)
{
  auto previous = group_->getCurrentJointValues();
  int calm = 0, still = 0;
  const auto end = Wall::now() + 20s;
  while (Wall::now() < end) {
    // 100 ms samples with 0.0001 rad: 1 mrad/s settle criterion.
    std::this_thread::sleep_for(100ms);
    auto state = group_->getCurrentState(2.0);
    require(static_cast<bool>(state), "Fresh arm state missing");
    std::vector<double> current;state->copyJointGroupPositions(names_.group, current);
    require(current.size() == 7 && previous.size() == 7, "Incomplete arm state");
    double delta = 0;
    for (size_t i = 0; i < 7; ++i) {delta = std::max(delta, std::abs(current[i] - previous[i]));}
    bool near = true;
    double position_error = 0.0, angle_error = 0.0;
    if (target) {
      state->update();
      const auto & actual = state->getGlobalLinkTransform(names_.tcp);
      position_error = (actual.translation() - point(*target)).norm();
      angle_error = Eigen::Quaterniond(actual.rotation()).angularDistance(rotation(*target));
      near = position_error < position_tolerance && angle_error < angle_tolerance;
    }
    still = delta < 0.0001 ? still + 1 : 0;
    calm = still > 0 && near ? calm + 1 : 0;
    previous = current;
    if (calm >= 3) {return;}
    if (allow_pickup_correction && target && still >= 3 && !near &&
      position_error < 0.003 && angle_error < 0.015)
    {
      RCLCPP_INFO(node_->get_logger(),
        "PICK APPROACH CORRECTION: position_error=%.3f mm angle=%.4f rad",
        position_error * 1000, angle_error);
      linear(*target, 0.01, LinearMode::pickup);
      waitAt(target, position_tolerance, angle_tolerance);
      RCLCPP_INFO(node_->get_logger(), "PICK APPROACH CORRECTION PASSED");
      return;
    }
  }
  const auto actual = group_->getCurrentPose(names_.tcp).pose;
  if (target) {
    RCLCPP_ERROR(node_->get_logger(), "SETTLE FAILED: position_error=%.3f mm angle=%.4f rad",
      1000 * (point(actual) - point(*target)).norm(),
      rotation(actual).angularDistance(rotation(*target)));
  }
  auto state = group_->getCurrentState(2.0);
  if (state) {
    for (const auto & name : state->getJointModelGroup(names_.group)->getVariableNames()) {
      RCLCPP_ERROR(node_->get_logger(), "SETTLE JOINT %s actual=%.6f", name.c_str(),
        state->getVariablePosition(name));
    }
  }
  throw std::runtime_error("Arm not settled at target; refusing next motion");
}

// The test narrows joint5 planning bounds to +/-2.60 rad (physical stop 2.876 rad). A plan that
// ends on that artificial bound can settle a few microradians outside it, and MoveIt then
// rejects every next plan. Clamp only such tiny excursions (<= 0.005 rad, below the default
// 0.01 rad execution start tolerance); larger violations are left for MoveIt to reject.
void ArmMotion::setClampedStartState()
{
  auto current = group_->getCurrentState(2.0);
  require(static_cast<bool>(current), "No planning start state");
  moveit::core::RobotState start(*current);
  for (const auto * joint : start.getJointModelGroup(names_.group)->getActiveJointModels()) {
    const auto & name = joint->getName();
    const auto & bounds = joint->getVariableBounds(name);
    const double value = start.getVariablePosition(name);
    const double excess = std::max(bounds.min_position_ - value, value - bounds.max_position_);
    if (excess > 0 && excess <= 0.005) {
      start.setVariablePosition(name,
        std::clamp(value, bounds.min_position_, bounds.max_position_));
      RCLCPP_WARN(node_->get_logger(),
        "START STATE CLAMP: %s actual=%.6f excess=%.6f rad (planning bound only)",
        name.c_str(), value, excess);
    }
  }
  start.update();
  group_->setStartState(start);
}

double ArmMotion::planDuration(const Group::Plan & plan)
{
  const auto & points = plan.trajectory.joint_trajectory.points;
  if (points.empty()) {return 0.0;}
  const auto & t = points.back().time_from_start;
  return t.sec + 1e-9 * t.nanosec;
}

void ArmMotion::reportClearance(const Group::Plan & plan, const std::string & label)
{
  planning_scene::PlanningScene scene(group_->getRobotModel());
  if (!scene.setPlanningSceneMsg(sceneSnapshot())) {return;}
  auto state = scene.getCurrentState();
  collision_detection::DistanceRequest request;
  request.group_name = names_.group;request.enableGroup(scene.getRobotModel());
  request.acm = &scene.getAllowedCollisionMatrix();
  request.type = collision_detection::DistanceRequestType::GLOBAL;
  const auto & points = plan.trajectory.joint_trajectory.points;
  const auto & joints = plan.trajectory.joint_trajectory.joint_names;
  double best = std::numeric_limits<double>::infinity();std::string a, b;size_t at = 0;
  for (size_t i = 0; i < points.size(); ++i) {
    state.setVariablePositions(joints, points[i].positions);state.update();
    for (const bool self : {false, true}) {
      collision_detection::DistanceResult result;
      if (self) {
        scene.getCollisionEnv()->distanceSelf(request, result, state);
      } else {
        scene.getCollisionEnv()->distanceRobot(request, result, state);
      }
      if (result.minimum_distance.distance < best) {
        best = result.minimum_distance.distance;at = i;
        a = result.minimum_distance.link_names[0];b = result.minimum_distance.link_names[1];
      }
    }
  }
  RCLCPP_INFO(node_->get_logger(), "%s CLEARANCE: min %.1f mm between %s and %s at %.0f%% of %zu points",
    label.c_str(), best * 1000, a.c_str(), b.c_str(),
    points.size() > 1 ? 100.0 * at / (points.size() - 1) : 0.0, points.size());
}

bool ArmMotion::probeCarryPath(const std::shared_ptr<planning_scene::PlanningScene> & scene,
  const moveit::core::RobotState & start, const Pose * grasp_box, double box_size,
  const EigenSTL::vector_Isometry3d & carried, const EigenSTL::vector_Isometry3d & free,
  double margin, std::string & why)
{
  const auto * group = start.getJointModelGroup(names_.group);
  const auto * tcp_link = start.getLinkModel(names_.tcp);
  auto probe = scene->diff();
  probe->setCurrentState(start);  // first the posture, then the attachment (setCurrentState
  if (grasp_box) {                // replaces the attached bodies)
    moveit_msgs::msg::CollisionObject remove;remove.id = object_binding_.id;
    remove.header.frame_id = "world";remove.operation = remove.REMOVE;
    probe->processCollisionObjectMsg(remove);
    auto posture = start;posture.update();
    const Eigen::Isometry3d grasp = posture.getGlobalLinkTransform(tcp_link);
    Eigen::Isometry3d box_world = Eigen::Isometry3d::Identity();
    box_world.translation() = point(*grasp_box);
    box_world.linear() = rotation(*grasp_box).toRotationMatrix();
    const Eigen::Isometry3d relative = grasp.inverse() * box_world;
    moveit_msgs::msg::AttachedCollisionObject attached;
    attached.link_name = names_.tcp;
    attached.touch_links = {names_.left_finger, names_.right_finger, names_.hand};
    const auto probe_id = object_binding_.id + "__carry_probe";
    require(!probe->getWorld()->hasObject(probe_id) && !start.hasAttachedBody(probe_id),
      "Carry probe identity collides with an existing object");
    attached.object.id = probe_id;attached.object.header.frame_id = names_.tcp;
    attached.object.operation = attached.object.ADD;
    shape_msgs::msg::SolidPrimitive primitive;primitive.type = primitive.BOX;
    primitive.dimensions = {box_size, box_size, box_size};
    Pose p;p.position.x = relative.translation().x();p.position.y = relative.translation().y();
    p.position.z = relative.translation().z();
    const Eigen::Quaterniond r(relative.rotation());
    p.orientation.w = r.w();p.orientation.x = r.x();p.orientation.y = r.y();p.orientation.z = r.z();
    attached.object.primitives.push_back(primitive);attached.object.primitive_poses.push_back(p);
    probe->processAttachedCollisionObjectMsg(attached);
  }
  const auto valid = [&probe, margin](moveit::core::RobotState * s,
    const moveit::core::JointModelGroup * joints, const double * values) {
      s->setJointGroupPositions(joints, values);s->update();
      return s->satisfiesBounds(joints) && jointLimitMargin(*s, joints) >= margin &&
             !probe->isStateColliding(*s);  // full state: the held box included
    };
  auto run = [&](moveit::core::RobotState & state, const EigenSTL::vector_Isometry3d & poses,
      const char * stage) {
      if (poses.empty()) {return true;}
      std::vector<moveit::core::RobotStatePtr> path;
      const double fraction = moveit::core::CartesianInterpolator::computeCartesianPath(
        &state, group, path, tcp_link, poses, true, moveit::core::MaxEEFStep(0.002, 0.02),
        moveit::core::CartesianPrecision{}, valid, kinematics::KinematicsQueryOptions());
      if (fraction < 0.999 || path.empty() || maxJointJump(path, group) > 0.05) {
        char text[96];
        std::snprintf(text, sizeof(text), "%s (%.0f%% feasible)", stage, 100.0 * fraction);
        why = text;
        return false;
      }
      state = *path.back();
      return true;
    };
  auto state = probe->getCurrentState();
  if (!run(state, carried, "carried path")) {return false;}
  // Released: the box stays where it was put down; the opened hand leaves without it.
  state.clearAttachedBodies();  // attached bodies live in the state, not in the world
  probe->setCurrentState(state);
  return run(state, free, "free retreat");
}

void ArmMotion::checkStartState(const std::string & label)
{
  planning_scene::PlanningScene scene(group_->getRobotModel());
  require(scene.setPlanningSceneMsg(sceneSnapshot()), label + " start scene import failed");
  const auto & state = scene.getCurrentState();
  const auto * group = state.getJointModelGroup(names_.group);
  std::string joints, outside;
  for (const auto & name : group->getVariableNames()) {
    const auto & b = state.getRobotModel()->getVariableBounds(name);
    const double q = state.getVariablePosition(name);
    char text[64];std::snprintf(text, sizeof(text), " %s=%.3f", name.c_str(), q);joints += text;
    if (q < b.min_position_ - 0.004 || q > b.max_position_ + 0.004) {outside += text;}
  }
  collision_detection::CollisionRequest request;request.contacts = true;request.max_contacts = 5;
  request.group_name = names_.group;  // only collisions of this arm's links
  collision_detection::CollisionResult result;
  scene.checkCollision(request, result, state);
  std::string pairs;
  for (const auto & [pair, contacts] : result.contacts) {pairs += " [" + pair.first + " <-> " + pair.second + "]";}
  if (outside.empty() && !result.collision) {return;}
  RCLCPP_ERROR(node_->get_logger(), "%s START STATE INVALID: outside bounds:%s; colliding:%s; joints:%s",
    label.c_str(), outside.empty() ? " none" : outside.c_str(), pairs.empty() ? " none" : pairs.c_str(),
    joints.c_str());
  throw std::runtime_error(label + ": the simulation started with the arm in an invalid posture "
    "(collapsed before its controller held it) - restart the simulation");
}

double ArmMotion::effectiveDuration(const Group::Plan & plan, double max_angular_speed)
{
  return planDuration(plan) * angularStretch(plan.trajectory, max_angular_speed);
}

bool ArmMotion::closestIk(const Pose & target_pose, double margin, std::vector<double> & best,
  double & best_change, const std::string & label, const IkAccept & accept)
{
  const auto postures = validIks(target_pose, margin, label, accept);
  if (postures.empty()) {best_change = 1e9;return false;}
  best = postures.front().joints;best_change = postures.front().change;
  return true;
}

std::vector<ArmMotion::IkPosture> ArmMotion::validIks(const Pose & target_pose, double margin,
  const std::string & label, const IkAccept & accept)
{
  // Owned by a shared_ptr: probes derive diff scenes from it.
  const auto scene_ptr = std::make_shared<planning_scene::PlanningScene>(group_->getRobotModel());
  auto & scene = *scene_ptr;
  require(scene.setPlanningSceneMsg(sceneSnapshot()), label + " IK scene import failed");
  const auto * group = scene.getRobotModel()->getJointModelGroup(names_.group);
  const auto valid = [&scene, margin](moveit::core::RobotState * s,
    const moveit::core::JointModelGroup * joints, const double * values) {
      s->setJointGroupPositions(joints, values);s->update();
      return jointLimitMargin(*s, joints) >= margin && !scene.isStateColliding(*s);
    };
  Eigen::Isometry3d target = Eigen::Isometry3d::Identity();
  target.translation() = point(target_pose);
  target.linear() = rotation(target_pose).toRotationMatrix();
  std::vector<double> current;
  scene.getCurrentState().copyJointGroupPositions(group, current);
  std::mt19937 rng(std::random_device{}());
  std::uniform_real_distribution<double> perturb(-0.5, 0.5);
  int solutions = 0, raw = 0, margin_fail = 0, collision_fail = 0, path_fail = 0;
  std::vector<IkPosture> postures;
  for (int attempt = 0; attempt < 24 && solutions < 6; ++attempt) {
    auto state = scene.getCurrentState();
    if (attempt > 0 && attempt <= 8) {
      auto near = current;
      for (auto & q : near) {q += perturb(rng);}
      state.setJointGroupPositions(group, near);state.enforceBounds(group);
    } else if (attempt > 8) {
      state.setToRandomPositions(group);
    }
    const auto seed = state;
    if (!state.setFromIK(group, target, names_.tcp, 0.05, valid)) {
      auto plain = seed;  // diagnosis: plain IK, then each check
      if (plain.setFromIK(group, target, names_.tcp, 0.05)) {
        ++raw;plain.update();
        if (jointLimitMargin(plain, group) < margin) {++margin_fail;}
        if (scene.isStateColliding(plain)) {++collision_fail;}
      }
      continue;
    }
    state.update();
    if (accept && !accept(scene_ptr, state)) {++path_fail;continue;}
    std::vector<double> joints;state.copyJointGroupPositions(group, joints);
    double change = 0;
    for (size_t i = 0; i < joints.size(); ++i) {change = std::max(change, std::abs(joints[i] - current[i]));}
    ++solutions;
    // Several seeds often converge to the same posture: keep each posture once.
    const bool known = std::any_of(postures.begin(), postures.end(),
      [&joints](const IkPosture & p) {
        for (size_t i = 0; i < joints.size(); ++i) {
          if (std::abs(p.joints[i] - joints[i]) > 0.01) {return false;}
        }
        return true;
      });
    if (!known) {postures.push_back({joints, change});}
  }
  std::sort(postures.begin(), postures.end(),
    [](const IkPosture & a, const IkPosture & b) {return a.change < b.change;});
  RCLCPP_INFO(node_->get_logger(),
    "%s IK: %d valid (<= 24 seeds, %zu distinct), closest max joint change %.2f rad; rejected "
    "by the following path: %d; invalid IK solutions: %d (margin < %.2f: %d, colliding: %d)",
    label.c_str(), solutions, postures.size(), postures.empty() ? 0.0 : postures.front().change,
    path_fail, raw, margin, margin_fail, collision_fail);
  return postures;
}

double ArmMotion::angularStretch(const moveit_msgs::msg::RobotTrajectory & trajectory,
  double max_angular_speed, double * peak_out)
{
  const auto & points = trajectory.joint_trajectory.points;
  const auto & joints = trajectory.joint_trajectory.joint_names;
  if (peak_out) {*peak_out = 0;}
  if (points.size() < 2) {return 1.0;}
  moveit::core::RobotState state(group_->getRobotModel());
  state.setToDefaultValues();
  const auto * tcp_link = state.getRobotModel()->getLinkModel(names_.tcp);
  auto pose = [&](const trajectory_msgs::msg::JointTrajectoryPoint & p) {
      state.setVariablePositions(joints, p.positions);state.update();
      return state.getGlobalLinkTransform(tcp_link);
    };
  double peak_w = 0, peak_v = 0;
  Eigen::Isometry3d last = pose(points.front());
  for (size_t i = 1; i < points.size(); ++i) {
    const Eigen::Isometry3d now = pose(points[i]);
    const double dt = rclcpp::Duration(points[i].time_from_start).seconds() -
      rclcpp::Duration(points[i - 1].time_from_start).seconds();
    if (dt > 1e-6) {
      peak_w = std::max(peak_w, Eigen::Quaterniond(last.rotation()).angularDistance(
        Eigen::Quaterniond(now.rotation())) / dt);
      peak_v = std::max(peak_v, (now.translation() - last.translation()).norm() / dt);
    }
    last = now;
  }
  if (peak_out) {*peak_out = peak_w;}
  last_peak_linear_ = peak_v;
  double k = 1.0;
  if (max_angular_speed > 0) {k = std::max(k, peak_w / max_angular_speed);}
  if (max_linear_speed_ > 0) {k = std::max(k, peak_v / max_linear_speed_);}
  return k;
}

double ArmMotion::limitTcpAngularSpeed(moveit_msgs::msg::RobotTrajectory & trajectory,
  double max_angular_speed, const std::string & label)
{
  auto & points = trajectory.joint_trajectory.points;
  double peak = 0;
  const double k = angularStretch(trajectory, max_angular_speed, &peak);
  if (points.size() < 2) {return 1.0;}
  const double before = rclcpp::Duration(points.back().time_from_start).seconds();
  if (k <= 1.0) {
    RCLCPP_INFO(node_->get_logger(),
      "CARRY SPEED LIMIT %s: peak hand_w=%.2f rad/s (<= %.2f), hand_v=%.2f m/s (<= %.2f)",
      label.c_str(), peak, max_angular_speed, last_peak_linear_, max_linear_speed_);
    return 1.0;
  }
  for (auto & p : points) {
    p.time_from_start = rclcpp::Duration::from_seconds(
      rclcpp::Duration(p.time_from_start).seconds() * k);
    for (auto & v : p.velocities) {v /= k;}
    for (auto & a : p.accelerations) {a /= k * k;}
  }
  RCLCPP_INFO(node_->get_logger(),
    "CARRY SPEED LIMIT %s: peak hand_w=%.2f rad/s (limit %.2f), hand_v=%.2f m/s (limit %.2f), "
    "slowed x%.2f (%.1f -> %.1f s)", label.c_str(), peak, max_angular_speed, last_peak_linear_,
    max_linear_speed_, k, before, before * k);
  return k;
}

void ArmMotion::setAdaptiveFreeSpeed(bool enabled, double slow_velocity, double slow_acceleration,
  double fast_clearance)
{
  require(slow_velocity > 0 && slow_velocity <= 1 && slow_acceleration > 0 && slow_acceleration <= 1 &&
    fast_clearance > 0, "Invalid adaptive free-speed parameters");
  adaptive_free_speed_ = enabled;slow_velocity_ = slow_velocity;
  slow_acceleration_ = slow_acceleration;fast_clearance_ = fast_clearance;
}

void ArmMotion::adaptFreeSpeed(Group::Plan & plan)
{
  if (!adaptive_free_speed_ || plan.trajectory.joint_trajectory.points.size() < 2) {return;}
  auto scene = std::make_shared<planning_scene::PlanningScene>(group_->getRobotModel());
  require(scene->setPlanningSceneMsg(sceneSnapshot()), "Adaptive free-speed scene import failed");
  auto start = scene->getCurrentState();
  moveit::core::robotStateMsgToRobotState(plan.start_state, start);
  robot_trajectory::RobotTrajectory route(group_->getRobotModel(), names_.group);
  route.setRobotTrajectoryMsg(start, plan.trajectory);
  collision_detection::DistanceRequest request;
  request.group_name = names_.group;
  request.enableGroup(group_->getRobotModel());
  request.acm = &scene->getAllowedCollisionMatrix();
  double world = std::numeric_limits<double>::infinity(), robot = world;
  const size_t count = route.getWayPointCount();
  // Partial mode needs every waypoint's clearance; whole-route mode only the minimum.
  std::vector<double> per_point(count, std::numeric_limits<double>::infinity());
  const size_t stride = partial_free_speed_ ? 1 : 2;
  for (size_t i = 0; i < count; i = (i + stride < count || i + 1 == count) ? i + stride : count - 1) {
    auto state = route.getWayPoint(i);state.update();
    collision_detection::DistanceResult to_world, to_robot;
    scene->getCollisionEnv()->distanceRobot(request, to_world, state);
    scene->getCollisionEnv()->distanceSelf(request, to_robot, state);
    world = std::min(world, to_world.minimum_distance.distance);
    robot = std::min(robot, to_robot.minimum_distance.distance);
    per_point[i] = std::min(to_world.minimum_distance.distance, to_robot.minimum_distance.distance);
  }
  const double clearance = std::min(world, robot);
  const double fast_s = planDuration(plan);
  if (clearance >= fast_clearance_) {
    RCLCPP_INFO(node_->get_logger(), "ADAPTIVE FREE SPEED: fast, clearance %.3f m (world %.3f, robot %.3f), %.2f s",
      clearance, world, robot, fast_s);
    return;
  }
  trajectory_processing::TimeOptimalTrajectoryGeneration timing;
  require(timing.computeTimeStamps(route, slow_velocity_, slow_acceleration_), "Adaptive free-speed retiming failed");
  if (partial_free_speed_) {
    const double slow_s = route.getDuration();
    if (stretchNearObstacles(plan, per_point, slow_s)) {return;}
  }
  route.getRobotTrajectoryMsg(plan.trajectory);
  RCLCPP_INFO(node_->get_logger(), "ADAPTIVE FREE SPEED: slow, clearance %.3f m (world %.3f, robot %.3f) < %.3f, %.2f -> %.2f s",
    clearance, world, robot, fast_clearance_, fast_s, planDuration(plan));
}

bool ArmMotion::stretchNearObstacles(Group::Plan & plan, const std::vector<double> & clearance, double slow_s)
{
  auto & points = plan.trajectory.joint_trajectory.points;
  const size_t n = points.size();
  const double fast_s = planDuration(plan);
  if (n < 2 || clearance.size() != n || !(fast_s > 0) || !(slow_s > fast_s)) {return false;}
  for (const auto & p : points) {
    if (p.velocities.size() != p.positions.size() || p.accelerations.size() != p.positions.size()) {return false;}
  }
  const auto seconds = [](const trajectory_msgs::msg::JointTrajectoryPoint & p) {
    return rclcpp::Duration(p.time_from_start).seconds();};
  std::vector<double> t(n), near;
  double spacing = 0;
  for (size_t i = 0; i < n; ++i) {
    t[i] = seconds(points[i]);
    if (i) {spacing = std::max(spacing, t[i] - t[i - 1]);}
    if (clearance[i] < fast_clearance_) {near.push_back(t[i]);}
  }
  if (near.empty()) {return false;}
  // Slow-down factor K: near obstacles the joints must stay within the slow
  // scaling (velocity and acceleration), and the factor is at least the
  // whole-route slow/fast duration ratio.
  const auto & names = plan.trajectory.joint_trajectory.joint_names;
  double K = slow_s / fast_s;
  for (size_t i = 0; i < n; ++i) {
    if (clearance[i] >= fast_clearance_) {continue;}
    for (size_t j = 0; j < names.size() && j < points[i].positions.size(); ++j) {
      const auto & b = group_->getRobotModel()->getVariableBounds(names[j]);
      if (b.velocity_bounded_ && b.max_velocity_ > 0) {
        K = std::max(K, std::abs(points[i].velocities[j]) / (slow_velocity_ * b.max_velocity_));
      }
      if (b.acceleration_bounded_ && b.max_acceleration_ > 0) {
        K = std::max(K, std::sqrt(std::abs(points[i].accelerations[j]) / (slow_acceleration_ * b.max_acceleration_)));
      }
    }
  }
  double peak_fast = 0;
  for (const auto & p : points) {for (double a : p.accelerations) {peak_fast = std::max(peak_fast, std::abs(a));}}
  for (double ramp : {0.6, 1.2, 2.4}) {
    // k(t)=K within one waypoint spacing of a near point, smoothstep down to 1
    // over `ramp` seconds of the fast timing. k and dk/dt stay continuous.
    const auto k = [&](double time) {
      double weight = 0;
      for (double c : near) {
        const double d = std::abs(time - c);
        const double x = (d - spacing) / ramp;
        weight = std::max(weight, d <= spacing ? 1. : x >= 1 ? 0. : 1 - x * x * (3 - 2 * x));
      }
      return 1 + (K - 1) * weight;
    };
    const double h = 1e-4;
    std::vector<double> tau(n, 0.);
    for (size_t i = 1; i < n; ++i) {
      const int steps = 40;double sum = 0;
      for (int s = 0; s < steps; ++s) {
        const double a = t[i - 1] + (t[i] - t[i - 1]) * s / steps, b = t[i - 1] + (t[i] - t[i - 1]) * (s + 1) / steps;
        sum += 0.5 * (k(a) + k(b)) * (b - a);
      }
      tau[i] = tau[i - 1] + sum;
    }
    auto stretched = points;double peak = 0;
    for (size_t i = 0; i < n; ++i) {
      const double ki = k(t[i]), dk = (k(t[i] + h) - k(t[i] - h)) / (2 * h);
      for (size_t j = 0; j < stretched[i].positions.size(); ++j) {
        const double v = points[i].velocities[j], a = points[i].accelerations[j];
        stretched[i].velocities[j] = v / ki;
        stretched[i].accelerations[j] = a / (ki * ki) - v * dk / (ki * ki * ki);
        peak = std::max(peak, std::abs(stretched[i].accelerations[j]));
      }
      stretched[i].time_from_start = rclcpp::Duration::from_seconds(tau[i]);
    }
    // Never accelerate harder than the fast timing already did.
    if (peak > peak_fast + 1e-9) {continue;}
    // The stretched route must not end up slower than the whole-route slow timing.
    if (tau.back() >= slow_s) {break;}
    size_t slowed = 0;
    for (size_t i = 0; i < n; ++i) {slowed += k(t[i]) > 1.001;}
    points = std::move(stretched);
    RCLCPP_INFO(node_->get_logger(),
      "ADAPTIVE FREE SPEED: partial, %zu/%zu waypoints closer than %.3f m, %zu slowed x%.2f (ramp %.1f s), %.2f -> %.2f s (whole-route slow %.2f s)",
      near.size(), n, fast_clearance_, slowed, K, ramp, fast_s, planDuration(plan), slow_s);
    return true;
  }
  RCLCPP_INFO(node_->get_logger(), "ADAPTIVE FREE SPEED: partial timing not better or too abrupt; whole-route slow");
  return false;
}

void ArmMotion::executePlan(const PlanOptions & options, const Accept & accept, const Run & run)
{
  Group::Plan plan;int accepted = 0;double best = 0;
  std::vector<double> durations;
  for (int attempt = 0; attempt < options.attempts && accepted < options.best_of; ++attempt) {
    if (options.clamp_start) {setClampedStartState();} else {group_->setStartStateToCurrentState();}
    Group::Plan candidate;
    if (group_->plan(candidate) == moveit::core::MoveItErrorCode::SUCCESS &&
      (adaptFreeSpeed(candidate), true) && (!accept || accept(candidate)))
    {
      const double cost = options.cost ? options.cost(candidate) : planDuration(candidate);
      durations.push_back(cost);
      if (accepted == 0 || cost < best) {plan = candidate;best = cost;}
      ++accepted;
      continue;
    }
    if (options.log_attempts) {
      RCLCPP_WARN(node_->get_logger(), "PLAN ATTEMPT %d/%d rejected; replanning",
        attempt + 1, options.attempts);
    }
  }
  require(accepted > 0, "Planning failed");
  if (options.best_of > 1) {
    std::string all;
    for (double d : durations) {all += (all.empty() ? "" : ", ") + std::to_string(d).substr(0, 4);}
    RCLCPP_INFO(node_->get_logger(), "PLAN SELECTED: best of %d accepted, %.1f s (%s: %s)",
      accepted, best, options.cost ? "effective s" : "s", all.c_str());
  }
  if (run) {run(plan);return;}
  if (before_execute_) {before_execute_();}
  require(group_->execute(plan) == moveit::core::MoveItErrorCode::SUCCESS, "Execution failed");
}

void ArmMotion::addBox(const Pose & box, double size)
{
  moveit_msgs::msg::CollisionObject object;object.header.frame_id = "world";
  object.id = object_binding_.id;object.operation = object.ADD;
  shape_msgs::msg::SolidPrimitive primitive;primitive.type = primitive.BOX;
  primitive.dimensions = {size, size, size};
  object.primitives.push_back(primitive);object.primitive_poses.push_back(box);
  require(scene_->applyCollisionObject(object), "Planning box synchronization failed");
}

void ArmMotion::syncHeldBox(const Pose & box, const Pose & tcp, double size)
{
  const Eigen::Vector3d relative = rotation(tcp).inverse() * (point(box) - point(tcp));
  const Eigen::Quaterniond q = rotation(tcp).inverse() * rotation(box);
  moveit_msgs::msg::AttachedCollisionObject attached;
  attached.link_name = names_.tcp;
  attached.touch_links = {names_.left_finger, names_.right_finger, names_.hand};
  attached.object.id = object_binding_.id;attached.object.header.frame_id = names_.tcp;
  attached.object.operation = attached.object.ADD;
  shape_msgs::msg::SolidPrimitive primitive;primitive.type = primitive.BOX;
  primitive.dimensions = {size, size, size};
  Pose p;p.position.x = relative.x();p.position.y = relative.y();p.position.z = relative.z();
  p.orientation.w = q.w();p.orientation.x = q.x();p.orientation.y = q.y();p.orientation.z = q.z();
  attached.object.primitives.push_back(primitive);attached.object.primitive_poses.push_back(p);
  require(scene_->applyAttachedCollisionObject(attached), "Cannot synchronize held planning box");
}

void ArmMotion::attachBox()
{
  group_->attachObject(object_binding_.id, names_.tcp,
    {names_.left_finger, names_.right_finger, names_.hand});
  const auto end = Wall::now() + 5s;
  while (scene_->getAttachedObjects({object_binding_.id}).empty() && Wall::now() < end) {
    std::this_thread::sleep_for(100ms);
  }
  require(!scene_->getAttachedObjects({object_binding_.id}).empty(), "Planning attachment failed");
}

void ArmMotion::detachBox()
{
  group_->detachObject(object_binding_.id);
  const auto end = Wall::now() + 5s;
  while (!scene_->getAttachedObjects({object_binding_.id}).empty() && Wall::now() < end) {
    std::this_thread::sleep_for(100ms);
  }
  require(scene_->getAttachedObjects({object_binding_.id}).empty(), "Planning detach failed");
}

void ArmMotion::setBoxCollisions(const std::vector<std::pair<std::string, bool>> & entries)
{
  auto client = node_->create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene");
  require(client->wait_for_service(10s), "Planning scene unavailable");
  auto request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
  request->components.components =
    moveit_msgs::msg::PlanningSceneComponents::ALLOWED_COLLISION_MATRIX;
  auto future = client->async_send_request(request);
  require(future.wait_for(5s) == std::future_status::ready, "Collision matrix timeout");
  auto acm = future.get()->scene.allowed_collision_matrix;
  const auto ensure = [&acm](const std::string & name) {
      const auto it = std::find(acm.entry_names.begin(), acm.entry_names.end(), name);
      if (it != acm.entry_names.end()) {return static_cast<size_t>(it - acm.entry_names.begin());}
      acm.entry_names.push_back(name);
      for (auto & row : acm.entry_values) {row.enabled.push_back(false);}
      moveit_msgs::msg::AllowedCollisionEntry row;
      row.enabled.resize(acm.entry_names.size(), false);
      acm.entry_values.push_back(row);
      return acm.entry_names.size() - 1;
    };
  const size_t box = ensure(object_binding_.id);
  for (const auto & [name, allowed] : entries) {
    const size_t index = ensure(name);
    acm.entry_values[box].enabled[index] = allowed;acm.entry_values[index].enabled[box] = allowed;
  }
  moveit_msgs::msg::PlanningScene diff;diff.is_diff = true;diff.allowed_collision_matrix = acm;
  require(scene_->applyPlanningScene(diff), "Box collision allowance update failed");
}

}  // namespace fr3_cooperative_control
