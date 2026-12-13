// Right arm: parks the left arm, picks the box from the table hand-off cell and places it in
// the target shelf cell. Attachment affects planning only; every step is verified physically.
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Geometry>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_state/cartesian_interpolator.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.hpp>
#include <rclcpp/rclcpp.hpp>

#include "fr3_cooperative_control/right_transfer.hpp"
#include "fr3_cooperative_control/arm_motion.hpp"
#include "fr3_cooperative_control/box_tracker.hpp"
#include "fr3_cooperative_control/box_weld.hpp"
#include "fr3_cooperative_control/common.hpp"
#include "fr3_cooperative_control/contact_monitor.hpp"
#include "fr3_cooperative_control/controllers.hpp"
#include "fr3_cooperative_control/gripper.hpp"
#include "fr3_cooperative_control/world_model.hpp"

using namespace std::chrono_literals;
namespace fc = fr3_cooperative_control;
using fc::LinearMode;
using fc::Pose;
using fc::Wall;
using fc::point;
using fc::require;
using fc::rotation;
using Group = fc::Group;

namespace
{
double jointLimitMargin(
  const moveit::core::RobotState & state, const moveit::core::JointModelGroup * group)
{
  return fc::ArmMotion::jointLimitMargin(state, group);
}
fc::ContactPolicy rightPolicy(const fc::TaskConfig & task)
{
  fc::ContactPolicy policy;
  // The target board is the only surface the carried box may rest on while seating.
  policy.support_collision = !task.target_support_collision.empty() ?
    task.target_support_collision :
    task.target_shelf + "_level_" + std::to_string(task.target_level) + "_collision";
  policy.seat_allows_support_only = true;
  policy.log_each_unexpected = true;
  return policy;
}
fc::MotionProfile rightProfile()
{
  fc::MotionProfile profile;
  profile.fine_scale_threshold = 0.02;
  profile.coarse_position_tolerance = 0.0005;
  profile.coarse_angle_tolerance = 0.005;
  profile.fine_angle_tolerance = 0.0015;
  return profile;
}

class RightTablePick
{
public:
  explicit RightTablePick(rclcpp::Node::SharedPtr node)
  : node_(node), names_("right"), task_(fc::TaskConfig::fromParameters(*node)),
    box_(node, task_.box_size, task_.gazebo_z_offset), gripper_(node, names_),
    contacts_(node, names_, rightPolicy(task_)),
    motion_(node, names_, rightProfile(), [this] {safe();}, nullptr)
  {
    fc::setSpeedScale(task_.speed_scale);
    fc::setVerifyMode(task_.verify);
    if (task_.rigid_grasp) {
      left_weld_ = std::make_unique<fc::BoxWeld>(node_, "left");
      right_weld_ = std::make_unique<fc::BoxWeld>(node_, "right");
    }
    std::string shelf_topic = "/placement/shelf2_contacts";
    node_->get_parameter_or<std::string>("target_contacts_topic", shelf_topic, shelf_topic);
    contacts_.addSurface("TABLE", "/placement/table_contacts", "", false);
    contacts_.setGazeboZOffset(task_.gazebo_z_offset);
    motion_.setCarryLinearLimit(task_.carry_linear_velocity);
    contacts_.addSurface("SHELF", shelf_topic, rightPolicy(task_).support_collision, true,
      [this] {return monitor_shelf_.load();});
  }

  void run(const std::string & stage, bool left_placed)
  {
    require(stage == "pick" || stage == "shelf_hold" || stage == "shelf_place" ||
      stage == "left_park",
        "Invalid right-arm stage");
    // Rigid-grasp test mode: without the left stage nobody has released the spawn welds.
    if (right_weld_ && !left_placed) {left_weld_->release(true);right_weld_->release(true);}
    monitor_shelf_ = stage == "shelf_place";
    const bool ready = fc::waitForControllers(node_,
      {"arm_1_controller", "arm_2_controller", "right_gripper_controller",
        "right_gripper_finger2_controller"}, 90s);
    require(ready && gripper_.waitForServer(20s), "Right arm/gripper not ready");
    motion_.connect();
    world_ = std::make_unique<fc::WorldModel>(arm().getRobotModel(), task_);
    cell_ = world_->targetCell();
    inward_ = world_->targetShelf().inward();
    Group left(node_, "arm_1");
    arm().setEndEffectorLink(tcp());arm().setPoseReferenceFrame("world");
    arm().setPlanningTime(10);arm().setNumPlanningAttempts(3);
    arm().setGoalPositionTolerance(0.0005);arm().setGoalOrientationTolerance(0.001);
    arm().setMaxVelocityScalingFactor(task_.free_velocity);
    arm().setMaxAccelerationScalingFactor(task_.free_acceleration);
    require(arm().startStateMonitor(15) && left.startStateMonitor(15), "Robot state unavailable");
    require(motion_.scene().getAttachedObjects({"target_box"}).empty(),
        "Box still attached; restart simulation");
    const fc::Cell handoff = world_->handoffCell();
    const auto table_box = box_.stable();
    require((point(table_box) - handoff.center).norm() < 0.006,
      "Box not resting at the table pickup location");
    waitTableSupport();addBox(table_box);configureContacts(false);
    RCLCPP_INFO(node_->get_logger(), "LEFT PARK START: box collisions enabled for left fingers");
    if (left_placed) {
      parkLeftAfterPlacement(left);
    } else {
      park(left);
    }
    waitTableSupport();
    require((point(box_.fresh()) - point(table_box)).norm() < 0.001,
      "Box moved while parking the left arm");
    RCLCPP_INFO(node_->get_logger(), "LEFT PARK PASSED");
    if (stage == "left_park") {return;}
    motion_.checkStartState("RIGHT ARM");  // as the left arm
    gripper_.command(0.04, false);
    park(arm());
    const auto initial = box_.stable();
    up_face_ = fc::upFace(rotation(initial));
    RCLCPP_INFO(node_->get_logger(), "UP FACE: box face (%.0f, %.0f, %.0f) is up%s",
      up_face_.x(), up_face_.y(), up_face_.z(),
      task_.keep_up_face ? " and must stay up" : " (rule off)");
    require((point(initial) - point(table_box)).norm() < 0.001, "Box moved while parking arms");
    safe();addBox(initial);
    Pose pick, pre;
    const auto approach = choosePickup(initial, pick, pre);
    require(arm().execute(approach) == moveit::core::MoveItErrorCode::SUCCESS,
      "Right pickup approach execution failed");
    motion_.waitAt(&pre, 0.001, 0.01, true);
    configureContacts(true);
    motion_.linear(pick, 0.1, LinearMode::pickup);motion_.waitAt(&pick, 0.0005, 0.005);
    safe();waitTableSupport();
    RCLCPP_INFO(node_->get_logger(), "RIGHT PICK TARGET SETTLED: closing right gripper");
    gripper_.command(fc::kGraspTarget, true);
    if (right_weld_) {right_weld_->attach();}  // test mode: rigid for the transfer motions
    const auto grasped = box_.stable();const auto tcp_pose = arm().getCurrentPose(tcp()).pose;
    const Eigen::Vector3d reference =
      rotation(tcp_pose).inverse() * (point(grasped) - point(tcp_pose));
    const Eigen::Quaterniond reference_angle = rotation(tcp_pose).inverse() * rotation(grasped);
    addBox(grasped);
    motion_.attachBox();
    Pose lifted = pick;lifted.position.z += 0.08;
    motion_.linear(lifted, 0.1, LinearMode::pickup);motion_.waitAt(&lifted, 0.001, 0.01);safe();
    const auto lifted_box = box_.stable();
    const double rise = lifted_box.position.z - initial.position.z;
    RCLCPP_INFO(node_->get_logger(), "RIGHT PHYSICAL LIFT: %.3f mm", rise * 1000);
    require(std::abs(rise - 0.08) < 0.005 &&
      (point(lifted_box).head<2>() - point(initial).head<2>()).norm() < 0.005,
      "Physical box did not follow right-arm lift");
    const auto sim_start = node_->now();const auto wall_start = Wall::now();
    double drift = 0, angle = 0;
    const double pick_hold = fc::holdSeconds(3.0);
    while ((node_->now() - sim_start).seconds() < pick_hold) {
      require(Wall::now() - wall_start < 30s, "Right hold clock timed out");safe();
      const auto box = box_.fresh();const auto hand = arm().getCurrentPose(tcp()).pose;
      drift = std::max(drift,
          (rotation(hand).inverse() * (point(box) - point(hand)) - reference).norm());
      angle = std::max(angle,
          reference_angle.angularDistance(rotation(hand).inverse() * rotation(box)));
      require(drift < 0.005 && angle < 0.0873, "Right grasp slipped or rotated");
      require(welded() || contacts_.fingersFresh(1s),
        "Missing current physical right-finger contact");
      std::this_thread::sleep_for(100ms);
    }
    require(!onTable(), "Box still has fresh table contact after right lift");
    RCLCPP_INFO(node_->get_logger(),
      "RIGHT PICK TEST PASSED: lift=%.3f mm hold=%.1f sim s drift=%.3f mm angle=%.3f deg; right gripper stays closed",
      rise * 1000, pick_hold, drift * 1000, angle * 180 / M_PI);
    if (stage == "pick") {return;}
    contacts_.setCarrying(true);
    configureContacts(true, false);
    if (stage == "shelf_place") {
      raiseForShelfTransfer();
      holdAt("RIGHT CLEARANCE", reference, reference_angle, drift, angle, 1.0);
      placeOnShelf(reference, reference_angle);
      return;
    }
    Pose high = arm().getCurrentPose(tcp()).pose;
    high.position.z += 0.10;
    RCLCPP_INFO(node_->get_logger(), "RIGHT CLEARANCE START: 100 mm additional vertical lift");
    motion_.linear(high);motion_.waitAt(&high, 0.001, 0.01);
    holdAt("RIGHT CLEARANCE", reference, reference_angle, drift, angle);
    Pose shelf = high;
    shelf.orientation.x = -0.5;shelf.orientation.y = -0.5;
    shelf.orientation.z = -0.5;shelf.orientation.w = 0.5;
    const Eigen::Vector3d desired_center = frontCenter();
    const Eigen::Vector3d target = desired_center - rotation(shelf) * reference;
    shelf.position.x = target.x();shelf.position.y = target.y();shelf.position.z = target.z();
    arm().setMaxVelocityScalingFactor(task_.carry_velocity);
    arm().setMaxAccelerationScalingFactor(task_.carry_acceleration);
    RCLCPP_INFO(node_->get_logger(),
        "RIGHT SHELF TRANSFER START: box target=(%.3f, %.3f, %.4f)", desired_center.x(),
        desired_center.y(), desired_center.z());
    arm().setPoseTarget(shelf);
    motion_.executePlan(fc::PlanOptions{}, nullptr, [this](const Group::Plan & plan) {
        moveit_msgs::msg::RobotTrajectory limited = plan.trajectory;
        motion_.limitTcpAngularSpeed(limited, task_.carry_angular_velocity, "SHELF FRONT");
        safe();
        require(arm().execute(limited) == moveit::core::MoveItErrorCode::SUCCESS,
          "Execution failed");
      });
    arm().clearPoseTargets();
    motion_.waitAt(&shelf, 0.0015, 0.005);
    holdAt("RIGHT SHELF FRONT", reference, reference_angle, drift, angle);
    const auto shelf_box = box_.fresh();
    const double center_error = (point(shelf_box) - desired_center).norm();
    const double face_tilt = std::acos(std::clamp(
      rotation(shelf_box).toRotationMatrix().row(2).cwiseAbs().maxCoeff(), 0.0, 1.0));
    require(center_error < 0.01 && face_tilt < 0.0873, "Box not held level at shelf-front target");
    RCLCPP_INFO(node_->get_logger(),
      "RIGHT SHELF HOLD PASSED: center_error=%.3f mm drift=%.3f mm angle=%.3f deg tilt=%.3f deg; no release",
      center_error * 1000, drift * 1000, angle * 180 / M_PI, face_tilt * 180 / M_PI);
  }

private:
  Group & arm() {return motion_.group();}
  // Test mode: while welded Gazebo reports no finger contacts, so finger checks are skipped.
  bool welded() const {return right_weld_ && right_weld_->attached();}
  const std::string & tcp() const {return names_.tcp;}
  void addBox(const Pose & box) {motion_.addBox(box, task_.box_size);}
  void syncHeldBox(const Pose & box, const Pose & tcp_pose)
  {
    motion_.syncHeldBox(box, tcp_pose, task_.box_size);
  }
  void executePlan() {motion_.executePlan(fc::PlanOptions{});}

  // Target-cell geometry. `inward_` points from the robots into the target shelf.
  // In front of the shelf at the approach height (12 cm out, 8 cm above the resting centre).
  Eigen::Vector3d frontCenter() const
  {
    return cell_.center + Eigen::Vector3d(0, -inward_ * 0.12, task_.shelf_lift);
  }
  // Inside the shelf at the approach height, above the resting centre.
  Eigen::Vector3d insertCenter() const
  {
    return cell_.center + Eigen::Vector3d(0, 0, task_.shelf_lift);
  }
  // Lowest allowed bottom of the carried box during the shelf transfer: 8 cm above the tabletop
  // over the table, 17.5 mm above the target board near the target shelf, and the lower of the
  // two in between. (Level 2: 0.48 m everywhere, the former single floor.)
  double boxFloor(const Eigen::Vector3d & center) const
  {
    const double table_floor = world_->table().top() + 0.08;
    const double board_floor = cell_.surface + 0.0175;
    if (world_->overTable(center, 0.03)) {return table_floor;}
    const auto & shelf = world_->targetShelf();
    const auto & board = shelf.board(task_.target_level);
    const bool near_shelf = inward_ * center.y() >= inward_ * shelf.frontY() - 0.10 &&
      std::abs(center.x() - board.center.x()) <= 0.5 * board.size.x() + 0.10;
    return near_shelf ? board_floor : std::min(table_floor, board_floor);
  }
  // y limit along the shelf direction, `back` metres in front of the cell centre.
  double limitBefore(double back) const {return cell_.center.y() - inward_ * back;}

  Eigen::Quaterniond nearestCubeRotation(const Eigen::Quaterniond & current)
  {
    return fc::nearestCubeRotation(current);
  }
  struct ShelfTransfer
  {
    Group::Plan turn;
    moveit_msgs::msg::RobotTrajectory advance;
    Pose midpoint;
  };

  void raiseForShelfTransfer()
  {
    safe();
    planning_scene::PlanningScene scene(arm().getRobotModel());
    require(scene.setPlanningSceneMsg(motion_.sceneSnapshot()),
        "Clearance lift scene import failed");
    auto start = scene.getCurrentState();
    start.update();
    const auto * group = start.getJointModelGroup(names_.group);
    const auto & tcp_pose = start.getGlobalLinkTransform(tcp());
    const Eigen::Quaterniond orientation(tcp_pose.rotation());
    Pose target;
    target.position.x = tcp_pose.translation().x();
    target.position.y = tcp_pose.translation().y();
    target.orientation.w = orientation.w();
    target.orientation.x = orientation.x();
    target.orientation.y = orientation.y();
    target.orientation.z = orientation.z();
    for (const double rise : {0.10, 0.08, 0.06, 0.04}) {
      target.position.z = tcp_pose.translation().z() + rise;
      std::vector<moveit::core::RobotStatePtr> path;
      if (!motion_.checkedFinePath(scene, start, target, path)) {
        RCLCPP_INFO(node_->get_logger(), "RIGHT CLEARANCE CANDIDATE REJECTED: %.0f mm, path",
          rise * 1000);
        continue;
      }
      double margin = std::numeric_limits<double>::infinity();
      robot_trajectory::RobotTrajectory trajectory(arm().getRobotModel(), group);
      for (const auto & waypoint : path) {
        margin = std::min(margin, jointLimitMargin(*waypoint, group));
        trajectory.addSuffixWayPoint(*waypoint, 0.0);
      }
      if (margin < 0.05) {
        RCLCPP_INFO(node_->get_logger(),
          "RIGHT CLEARANCE CANDIDATE REJECTED: %.0f mm, joint margin=%.4f rad",
          rise * 1000, margin);
        continue;
      }
      trajectory_processing::TimeOptimalTrajectoryGeneration timing(0.00001, 0.005, 0.000001);
      if (!timing.computeTimeStamps(trajectory, task_.carry_velocity, task_.carry_acceleration)) {
        continue;
      }
      bool valid = true;
      for (size_t i = 0; i < trajectory.getWayPointCount(); ++i) {
        const auto & waypoint = trajectory.getWayPoint(i);
        margin = std::min(margin, jointLimitMargin(waypoint, group));
        if (margin < 0.05 || scene.isStateColliding(waypoint, names_.group)) {
          valid = false;
          break;
        }
      }
      const auto & end = trajectory.getLastWayPoint().getGlobalLinkTransform(tcp());
      if (!valid || (end.translation() - point(target)).norm() >= 0.0005 ||
        Eigen::Quaterniond(end.rotation()).angularDistance(orientation) >= 0.005)
      {
        continue;
      }
      moveit_msgs::msg::RobotTrajectory motion;
      trajectory.getRobotTrajectoryMsg(motion);
      RCLCPP_INFO(node_->get_logger(), "RIGHT CLEARANCE START: %.0f mm, joint margin=%.4f rad",
        rise * 1000, margin);
      motion_.limitTcpAngularSpeed(motion, task_.carry_angular_velocity, "RIGHT CLEARANCE");
      safe();
      require(arm().execute(motion) == moveit::core::MoveItErrorCode::SUCCESS,
        "Clearance lift execution failed");
      motion_.waitAt(&target, 0.001, 0.01);
      auto actual = arm().getCurrentState(2.0);
      require(actual && jointLimitMargin(*actual, group) >= 0.05,
        "Measured clearance posture too close to joint limit");
      return;
    }
    throw std::runtime_error("No additional lift with enough joint margin");
  }

  // Carry to the shelf front, the same way the left arm carries to the hand-off: the current
  // hand turned about the vertical only (approach into the shelf; the box keeps its up face),
  // closest valid IK posture, best of 3 plans by execution time after the turn-rate cap, each
  // accepted only if checkShelfTransfer passes (floor, no early shelf entry, joint margin).
  // Returns false before any motion to fall back to the randomized two-stage search.
  bool transferToShelfFrontIk(const Eigen::Vector3d & relative,
    const Eigen::Quaterniond & relative_angle, Eigen::Quaterniond & aligned)
  {
    const Eigen::Quaterniond hand = rotation(arm().getCurrentPose(tcp()).pose);
    Eigen::Vector3d approach = hand * Eigen::Vector3d::UnitZ();approach.z() = 0;
    if (approach.norm() < 0.3) {
      RCLCPP_INFO(node_->get_logger(), "SHELF FRONT IK: top-down grasp; using the search");
      return false;
    }
    const double turn = std::atan2(inward_, 0.0) - std::atan2(approach.y(), approach.x());
    aligned = nearestCubeRotation(
      Eigen::Quaterniond(Eigen::AngleAxisd(turn, Eigen::Vector3d::UnitZ())) * hand *
      relative_angle) * relative_angle.inverse();
    if (task_.keep_up_face &&
      fc::upFaceError(aligned * relative_angle, up_face_) > fc::kUpFaceTolerance)
    {
      RCLCPP_WARN(node_->get_logger(), "SHELF FRONT IK: would turn the box; using the search");
      return false;
    }
    Pose front;
    front.orientation.w = aligned.w();front.orientation.x = aligned.x();
    front.orientation.y = aligned.y();front.orientation.z = aligned.z();
    const Eigen::Vector3d tcp_target = frontCenter() - aligned * relative;
    front.position.x = tcp_target.x();front.position.y = tcp_target.y();
    front.position.z = tcp_target.z();
    // As the left arm at the hand-off: only front postures from which the rest is feasible -
    // insertion and descent with the box, then the open-hand raise and retreat (a top-row
    // insertion once stopped at the joint1 margin, 0.049 rad).
    const Eigen::Vector3d insert_offset = insertCenter() - frontCenter();
    const double descent = insertCenter().z() - (cell_.center.z() + 0.002);
    const auto feasible = [&](const std::shared_ptr<planning_scene::PlanningScene> & scene,
      const moveit::core::RobotState & posture) {
        const Eigen::Isometry3d at_front = posture.getGlobalLinkTransform(tcp());
        Eigen::Isometry3d inserted = at_front;inserted.translation() += insert_offset;
        Eigen::Isometry3d lowered = inserted;lowered.translation().z() -= descent;
        Eigen::Isometry3d raised = lowered;raised.translation().z() += task_.shelf_lift;
        Eigen::Isometry3d out = raised;out.translation().y() -= inward_ * 0.12;
        std::string why;
        if (motion_.probeCarryPath(scene, posture, nullptr, task_.box_size,
          {inserted, lowered}, {raised, out}, kCarryProbeMargin, why)) {return true;}
        RCLCPP_INFO(node_->get_logger(), "SHELF FRONT posture rejected: %s", why.c_str());
        return false;
      };
    const auto postures = motion_.validIks(front, 0.07, "SHELF FRONT", feasible);
    if (postures.empty()) {return false;}
    auto scene = std::make_shared<planning_scene::PlanningScene>(arm().getRobotModel());
    require(scene->setPlanningSceneMsg(motion_.sceneSnapshot()), "Shelf front scene import failed");
    const double y_limit = limitBefore(0.118);  // must stay in front of the shelf opening
    fc::PlanOptions options;
    options.attempts = 10;options.clamp_start = true;options.log_attempts = true;
    options.best_of = 3;
    options.cost = [this](const Group::Plan & plan) {
        return motion_.effectiveDuration(plan, task_.carry_angular_velocity);
      };
    // The closest posture can have no accepted route (e.g. every plan to it dips the box below
    // the floor): try the next closest ones before the search, which turns the hand much more.
    const size_t tries = std::min(postures.size(), fc::ArmMotion::kPostureTries);
    for (size_t k = 0; k < tries; ++k) {
      bool executed = false;
      arm().setJointValueTarget(postures[k].joints);
      try {
        motion_.executePlan(options,
          [&](const Group::Plan & plan) {
            return checkShelfTransfer(plan.trajectory, *scene, relative, relative_angle, y_limit,
                     "front-ik");
          },
          [&](const Group::Plan & plan) {
            executed = true;
            RCLCPP_INFO(node_->get_logger(),
              "SHELF TRANSFER START (IK front, posture %zu/%zu, %.1f s planned)", k + 1, tries,
              fc::ArmMotion::planDuration(plan));
            executeShelfTransfer(plan.trajectory, relative, relative_angle);
          });
        return true;
      } catch (const std::exception & error) {
        if (executed) {throw;}
        RCLCPP_WARN(node_->get_logger(),
          "SHELF FRONT IK posture %zu/%zu (max joint change %.2f rad) NOT PLANNED (%s)%s", k + 1,
          tries, postures[k].change, error.what(),
          k + 1 < tries ? "; trying the next posture" : "; using the search");
      }
    }
    return false;
  }

  bool checkShelfTransfer(
    const moveit_msgs::msg::RobotTrajectory & msg, const planning_scene::PlanningScene & scene,
    const Eigen::Vector3d & relative, const Eigen::Quaterniond & relative_angle,
    double y_limit, const char * phase)
  {
    const auto & trajectory = msg.joint_trajectory;
    if (trajectory.points.empty()) {return false;}
    auto state = scene.getCurrentState();
    const auto * group = state.getJointModelGroup(names_.group);
    double min_margin = std::numeric_limits<double>::infinity();
    double max_reach = -std::numeric_limits<double>::infinity();  // along inward_
    double min_bottom = std::numeric_limits<double>::infinity();
    double min_slack = std::numeric_limits<double>::infinity();  // box bottom above its floor
    for (const auto & waypoint : trajectory.points) {
      state.setVariablePositions(trajectory.joint_names, waypoint.positions);
      state.update();
      min_margin = std::min(min_margin, jointLimitMargin(state, group));
      const auto & tcp_pose = state.getGlobalLinkTransform(tcp());
      const Eigen::Vector3d center = tcp_pose * relative;
      const Eigen::Matrix3d rotation = tcp_pose.linear() * relative_angle.toRotationMatrix();
      max_reach = std::max(max_reach, inward_ * center.y());
      const double box_bottom = center.z() - box_.half() * rotation.row(2).cwiseAbs().sum();
      min_bottom = std::min(min_bottom, box_bottom);
      min_slack = std::min(min_slack, box_bottom - boxFloor(center));
      if (!state.satisfiesBounds(group) || scene.isStateColliding(state, names_.group)) {
        return false;
      }
    }
    const bool accepted = min_margin >= 0.05 && max_reach <= inward_ * y_limit && min_slack >= 0;
    RCLCPP_INFO(node_->get_logger(),
      "SHELF TRANSFER %s: phase=%s joint margin=%.4f rad max_box_y=%.4f m min_box_bottom=%.4f m "
      "floor slack=%.4f m", accepted ? "PLAN" : "REJECTED", phase, min_margin,
      inward_ * max_reach, min_bottom, min_slack);
    return accepted;
  }

  Eigen::Quaterniond chooseShelfApproach(
    const Eigen::Vector3d & relative,
    const Eigen::Quaterniond & relative_angle, ShelfTransfer & transfer)
  {
    auto scene = std::make_shared<planning_scene::PlanningScene>(arm().getRobotModel());
    require(scene->setPlanningSceneMsg(motion_.sceneSnapshot()), "Shelf probe scene import failed");
    auto seating_scene = scene->diff();
    seating_scene->getAllowedCollisionMatrixNonConst().setEntry(
      "target_box", world_->targetShelf().link(), true);
    const auto * group = scene->getRobotModel()->getJointModelGroup(names_.group);
    const auto valid = [&seating_scene, this](moveit::core::RobotState * state,
      const moveit::core::JointModelGroup * joints, const double * values) {
        state->setJointGroupPositions(joints, values);
        state->update();
        return jointLimitMargin(*state, joints) >= 0.05 &&
               !seating_scene->isStateColliding(*state, names_.group);
      };
    const double half = std::sqrt(0.5);
    // First candidate: the current hand turned about the vertical only, until its horizontal
    // approach points into the shelf - the box keeps its up face (no roll; a pitched side
    // grasp from the table stays pitched). Then the former nominal hand orientations.
    std::vector<Eigen::Quaterniond> nominal;
    {
      const Eigen::Quaterniond hand(arm().getCurrentPose(tcp()).pose.orientation.w,
        arm().getCurrentPose(tcp()).pose.orientation.x,
        arm().getCurrentPose(tcp()).pose.orientation.y,
        arm().getCurrentPose(tcp()).pose.orientation.z);
      Eigen::Vector3d approach = hand * Eigen::Vector3d::UnitZ();approach.z() = 0;
      if (approach.norm() > 0.3) {
        const double turn = std::atan2(inward_, 0.0) - std::atan2(approach.y(), approach.x());
        // nearestCubeRotation(nominal * relative_angle) * relative_angle.inverse() below
        // returns this hand unchanged when the box is level under it.
        nominal.push_back(Eigen::Quaterniond(Eigen::AngleAxisd(turn, Eigen::Vector3d::UnitZ())) *
          hand);
      }
    }
    for (const auto & q : {Eigen::Quaterniond(0.5, -0.5, -0.5, -0.5),
        Eigen::Quaterniond(0.5, -0.5, 0.5, 0.5), Eigen::Quaterniond(0, half, half, 0)})
    {
      nominal.push_back(q);
    }
    // Midpoints in front of the shelf, relative to the target cell (dx, back, up).
    const std::array<Eigen::Vector3d, 6> midpoint_offsets = {
      Eigen::Vector3d(0.0, 0.32, 0.1075), Eigen::Vector3d(0.10, 0.32, 0.1075),
      Eigen::Vector3d(-0.10, 0.32, 0.1075), Eigen::Vector3d(0.0, 0.40, 0.1575),
      Eigen::Vector3d(0.10, 0.40, 0.1575), Eigen::Vector3d(-0.10, 0.40, 0.1575)};
    // Planning only: the held box has not moved yet. If the first search finds no
    // accepted approach, search once more with fresh random IK seeds.
    for (int pass = 0; pass < 2; ++pass) {
      if (pass > 0) {
        RCLCPP_WARN(node_->get_logger(),
          "SHELF APPROACH SEARCH RETRY: no accepted plan in pass 1, "
          "searching again (planning only)");
      }
      const auto deadline = Wall::now() + 35s;
      // Visit every hand orientation before spending another seed on the first one.
      // All variants share the existing per-pass time budget and safety checks.
      for (int attempt = 0; attempt < 16 && Wall::now() < deadline; ++attempt) {
        for (size_t variant = 0; variant < nominal.size() && Wall::now() < deadline; ++variant) {
          RCLCPP_INFO(node_->get_logger(),
            "SHELF SEARCH CANDIDATE: pass=%d seed=%d variant=%zu",
            pass + 1, attempt + 1, variant);
          const Eigen::Quaterniond q = nearestCubeRotation(nominal[variant] * relative_angle) *
            relative_angle.inverse();
          if (task_.keep_up_face &&
            fc::upFaceError(q * relative_angle, up_face_) > fc::kUpFaceTolerance)
          {
            RCLCPP_INFO(node_->get_logger(),
              "SHELF SEARCH variant=%zu skipped: it would turn the box onto another face", variant);
            continue;
          }
          Eigen::Isometry3d end = Eigen::Isometry3d::Identity();
          end.linear() = q.toRotationMatrix();
          end.translation() = cell_.center + Eigen::Vector3d(0, 0, 0.0002) - q * relative;
          Eigen::Isometry3d above = end;
          above.translation().z() += task_.shelf_lift - 0.0002;
          Eigen::Isometry3d front = above;
          front.translation().y() -= inward_ * 0.12;
          auto state = scene->getCurrentState();
          if (attempt > 0 || pass > 0) {state.setToRandomPositions(group);}
          if (!state.setFromIK(group, end, tcp(), 0.08, valid)) {continue;}
          std::vector<moveit::core::RobotStatePtr> reverse;
          const EigenSTL::vector_Isometry3d waypoints = {above, front};
          const double fraction = moveit::core::CartesianInterpolator::computeCartesianPath(
            &state, group, reverse, state.getLinkModel(tcp()), waypoints, true,
            moveit::core::MaxEEFStep(0.002), moveit::core::CartesianPrecision{}, valid,
            kinematics::KinematicsQueryOptions());
          if (fraction < 0.999 || reverse.empty()) {continue;}
          for (const auto & offset : midpoint_offsets) {
            if (Wall::now() >= deadline) {break;}
            const Eigen::Vector3d center = cell_.center +
              Eigen::Vector3d(offset.x(), -inward_ * offset.y(), offset.z());
            auto midpoint = front;
            midpoint.translation() = center - q * relative;
            if (planShelfTransfer(*scene, *reverse.back(), midpoint, relative, relative_angle,
                transfer))
            {
              // Same in-shelf posture for every midpoint: if it fails, move on to the next candidate.
              if (!probeShelfInterior(*seating_scene, *reverse.back(), q, relative)) {break;}
              RCLCPP_INFO(node_->get_logger(),
                "SHELF TWO-STAGE PLAN PASSED: pass=%d variant=%zu midpoint_box=(%.3f, %.3f, %.3f)",
                pass + 1, variant, center.x(), center.y(), center.z());
              return q;
            }
          }
        }
      }
    }
    throw std::runtime_error("No collision-checked two-stage shelf placement approach found");
  }

  // Rehearse the in-shelf motions the way placeOnShelf executes them (0.1 mm fine paths,
  // every waypoint >= kPlanJointMargin from the joint limits): insert, descent, seat and the
  // open-gripper retreat (up, then out). A posture that would slide onto a joint limit inside
  // the shelf is rejected before the arm moves.
  bool probeShelfInterior(
    const planning_scene::PlanningScene & scene, const moveit::core::RobotState & front,
    const Eigen::Quaterniond & q, const Eigen::Vector3d & relative)
  {
    const auto tcp_for = [&q, &relative](const Eigen::Vector3d & box_center) {
        const Eigen::Vector3d t = box_center - q * relative;
        Pose p;p.position.x = t.x();p.position.y = t.y();p.position.z = t.z();
        p.orientation.w = q.w();p.orientation.x = q.x();p.orientation.y = q.y();
        p.orientation.z = q.z();
        return p;
      };
    const Eigen::Vector3d rest = cell_.center;
    const std::array<std::pair<const char *, Eigen::Vector3d>, 5> stages = {{
      {"insert", insertCenter()},
      {"descent", rest + Eigen::Vector3d(0, 0, 0.002)},
      {"seat", rest},
      {"retreat-up", rest + Eigen::Vector3d(0, 0, task_.shelf_lift)},
      {"retreat-out", rest + Eigen::Vector3d(0, -inward_ * 0.12, task_.shelf_lift)}}};
    const auto * group = front.getJointModelGroup(names_.group);
    auto state = front;
    double margin = jointLimitMargin(state, group);
    for (const auto & [stage, center] : stages) {
      std::vector<moveit::core::RobotStatePtr> path;
      if (!motion_.checkedFinePath(scene, state, tcp_for(center), path, kPlanJointMargin)) {
        RCLCPP_INFO(node_->get_logger(), "SHELF INTERIOR PROBE REJECTED: stage=%s", stage);
        return false;
      }
      for (const auto & waypoint : path) {margin = std::min(margin, jointLimitMargin(*waypoint, group));}
      state = *path.back();
    }
    RCLCPP_INFO(node_->get_logger(), "SHELF INTERIOR PROBE PASSED: min joint margin=%.4f rad",
      margin);
    return true;
  }

  bool planShelfTransfer(
    const planning_scene::PlanningScene & scene, moveit::core::RobotState front,
    const Eigen::Isometry3d & midpoint, const Eigen::Vector3d & relative,
    const Eigen::Quaterniond & relative_angle, ShelfTransfer & transfer)
  {
    const auto * group = front.getJointModelGroup(names_.group);
    std::vector<moveit::core::RobotStatePtr> path;
    const double fraction = moveit::core::CartesianInterpolator::computeCartesianPath(
      &front, group, path, front.getLinkModel(tcp()), midpoint, true,
      moveit::core::MaxEEFStep(0.002), moveit::core::CartesianPrecision{},
      motion_.collisionCheck(scene), kinematics::KinematicsQueryOptions());
    if (fraction < 0.999 || path.size() < 2) {return false;}
    robot_trajectory::RobotTrajectory advance(arm().getRobotModel(), group);
    const auto & names = group->getVariableNames();
    for (size_t i = path.size(); i-- > 0; ) {
      if (i + 1 < path.size() && std::any_of(names.begin(), names.end(),
        [&path, i](const auto & name) {
          return std::abs(path[i]->getVariablePosition(name) -
            path[i + 1]->getVariablePosition(name)) > 0.05;
        }))
      {
        return false;
      }
      advance.addSuffixWayPoint(*path[i], 0.0);
    }
    trajectory_processing::TimeOptimalTrajectoryGeneration timing(0.00001, 0.01, 0.000001);
    if (!timing.computeTimeStamps(advance, task_.carry_velocity, task_.carry_acceleration)) {
      return false;
    }
    advance.getRobotTrajectoryMsg(transfer.advance);
    if (!checkShelfTransfer(transfer.advance, scene, relative, relative_angle,
        limitBefore(0.09), "advance"))
    {
      return false;
    }
    const auto & start = scene.getCurrentState();
    const auto & finish = *path.back();
    std::vector<double> joints;
    finish.copyJointGroupPositions(group, joints);
    if (!arm().setJointValueTarget(joints)) {return false;}

    bool planned = planDirectShelfTurn(scene, finish, relative, relative_angle, transfer.turn);
    for (int route = 0; !planned && route < 3; ++route) {
      arm().setStartState(start);
      if (arm().plan(transfer.turn) != moveit::core::MoveItErrorCode::SUCCESS) {continue;}
      planned = checkShelfTransfer(transfer.turn.trajectory, scene, relative, relative_angle,
          limitBefore(0.24), "turn");
    }
    arm().setStartStateToCurrentState();
    if (!planned) {return false;}

    transfer.midpoint.position.x = midpoint.translation().x();
    transfer.midpoint.position.y = midpoint.translation().y();
    transfer.midpoint.position.z = midpoint.translation().z();
    const Eigen::Quaterniond angle(midpoint.rotation());
    transfer.midpoint.orientation.w = angle.w();
    transfer.midpoint.orientation.x = angle.x();
    transfer.midpoint.orientation.y = angle.y();
    transfer.midpoint.orientation.z = angle.z();
    return true;
  }

  bool planDirectShelfTurn(
    const planning_scene::PlanningScene & scene, const moveit::core::RobotState & finish,
    const Eigen::Vector3d & relative, const Eigen::Quaterniond & relative_angle, Group::Plan & plan)
  {
    const auto & start = scene.getCurrentState();
    const auto * group = start.getJointModelGroup(names_.group);
    double max_delta = 0.0;
    for (const auto & name : group->getVariableNames()) {
      max_delta = std::max(max_delta,
          std::abs(finish.getVariablePosition(name) - start.getVariablePosition(name)));
    }
    const int steps = std::max(1, static_cast<int>(std::ceil(max_delta / 0.01)));
    robot_trajectory::RobotTrajectory turn(arm().getRobotModel(), group);
    auto sample = start;
    for (int i = 0; i <= steps; ++i) {
      start.interpolate(finish, static_cast<double>(i) / steps, sample);
      sample.update();
      turn.addSuffixWayPoint(sample, 0.0);
    }
    moveit_msgs::msg::RobotTrajectory motion;
    turn.getRobotTrajectoryMsg(motion);
    if (!checkShelfTransfer(motion, scene, relative, relative_angle, limitBefore(0.24),
        "direct-turn"))
    {
      return false;
    }
    trajectory_processing::TimeOptimalTrajectoryGeneration timing(0.00001, 0.01, 0.000001);
    if (!timing.computeTimeStamps(turn, task_.carry_velocity, task_.carry_acceleration)) {
      return false;
    }
    turn.getRobotTrajectoryMsg(motion);
    if (!checkShelfTransfer(motion, scene, relative, relative_angle, limitBefore(0.24),
        "timed-turn"))
    {
      return false;
    }
    plan.trajectory = std::move(motion);
    RCLCPP_INFO(node_->get_logger(), "SHELF DIRECT TURN SELECTED");
    return true;
  }

  bool onShelf()
  {
    safe();
    const auto board = contacts_.support();
    const auto surface = contacts_.surfaceBox("SHELF");
    const auto now = Wall::now();
    return now - board.wall < 1s && now - surface.wall < 1s &&
           node_->now().nanoseconds() - board.sim < 250000000;
  }
  void waitShelfSupport()
  {
    const auto end = Wall::now() + 15s;int64_t since = -1;
    while (Wall::now() < end) {
      const auto box = box_.fresh();const auto now = node_->now().nanoseconds();
      const bool good = onShelf() && std::abs(box_.bottom(box) - cell_.surface) < 0.001 &&
        box_.tilt(box) < 0.00873;
      if (!good) {since = -1;} else if (since < 0) {
        since = now;
      } else if (now - since >= fc::holdNanoseconds(1.0)) {
        RCLCPP_INFO(node_->get_logger(), "SHELF SUPPORT VERIFIED: %.1f sim s bottom_gap=%.3f mm",
          fc::holdSeconds(1.0), (box_.bottom(box) - cell_.surface) * 1000);return;
      }
      std::this_thread::sleep_for(100ms);
    }
    throw std::runtime_error("Target shelf support/level not verified; refusing opening");
  }
  void executeShelfTransfer(
    const moveit_msgs::msg::RobotTrajectory & plan, const Eigen::Vector3d & relative,
    const Eigen::Quaterniond & relative_angle)
  {
    constexpr double kMonitorTolerance = 0.035;  // measured box may sag 35 mm below its floor
    safe();
    moveit_msgs::msg::RobotTrajectory limited = plan;
    motion_.limitTcpAngularSpeed(limited, task_.carry_angular_velocity, "SHELF TRANSFER");
    auto execution = std::async(std::launch::async,
        [this, &limited]() {return arm().execute(limited);});
    double min_bottom = std::numeric_limits<double>::infinity();
    double max_drift = 0.0;
    std::pair<Pose, Pose> worst;
    fc::CarryTrace trace(node_, "SHELF TRANSFER");
    int consecutive_drift = 0;
    try {
      while (execution.wait_for(100ms) == std::future_status::timeout) {
        safe();
        const auto box = box_.fresh();
        const auto hand = arm().getCurrentPose(tcp()).pose;
        const auto hand_inverse = rotation(hand).inverse();
        const double drift = (hand_inverse * (point(box) - point(hand)) - relative).norm();
        const double angle = relative_angle.angularDistance(hand_inverse * rotation(box));
        trace.sample(hand, drift, angle);
        min_bottom = std::min(min_bottom, box_.bottom(box));
        if (drift > max_drift) {max_drift = drift;worst = {box, hand};}
        if (drift > 0.008 || angle > 0.1222) {gripReport("SHELF TRANSFER OVER LIMIT", box, hand,
            relative, relative_angle);}
        require(box_.bottom(box) > boxFloor(point(box)) - kMonitorTolerance,
          "Box descended below physical transfer clearance");
        consecutive_drift = (drift > 0.008 || angle > 0.1222) ? consecutive_drift + 1 : 0;
        require(consecutive_drift < 2, "Right grasp moved during shelf transfer");
        require(welded() || contacts_.fingersFresh(1s),
          "Finger contact lost during shelf transfer");
      }
    } catch (const std::exception & error) {
      RCLCPP_ERROR(node_->get_logger(), "SHELF TRANSFER STOP REQUESTED: %s", error.what());
      arm().stop();
      execution.wait();
      throw;
    }
    require(execution.get() == moveit::core::MoveItErrorCode::SUCCESS,
      "Shelf-front transfer execution failed");
    safe();
    RCLCPP_INFO(node_->get_logger(),
      "SHELF TRANSFER MONITOR PASSED: min_box_bottom=%.4f m max_sampled_drift=%.3f mm",
      min_bottom, max_drift * 1000);
    if (max_drift > 0) {gripReport("SHELF TRANSFER WORST", worst.first, worst.second, relative,
        relative_angle);}
  }
  void placeOnShelf(const Eigen::Vector3d & reference, const Eigen::Quaterniond & reference_angle)
  {
    auto box = box_.stable();auto hand = arm().getCurrentPose(tcp()).pose;
    syncHeldBox(box, hand);
    Eigen::Vector3d relative = rotation(hand).inverse() * (point(box) - point(hand));
    Eigen::Quaterniond relative_angle = rotation(hand).inverse() * rotation(box);
    arm().setGoalJointTolerance(0.00005);
    arm().setGoalPositionTolerance(0.00015);arm().setGoalOrientationTolerance(0.0005);
    arm().setMaxVelocityScalingFactor(task_.carry_velocity);
    arm().setMaxAccelerationScalingFactor(task_.carry_acceleration);
    arm().setPlanningTime(2.0);
    ShelfTransfer transfer;
    Eigen::Quaterniond aligned;
    // Same as the left arm to the hand-off: IK first, then the shortest plan to the front.
    const bool direct = task_.shelf_approach == "ik" &&
      transferToShelfFrontIk(relative, relative_angle, aligned);
    if (!direct) {
      aligned = chooseShelfApproach(relative, relative_angle, transfer);
      RCLCPP_INFO(node_->get_logger(), "SHELF TRANSFER TURN START");
      executeShelfTransfer(transfer.turn.trajectory, relative, relative_angle);
      motion_.waitAt(&transfer.midpoint, 0.001, 0.005);
      double middle_drift = 0, middle_angle = 0;
      holdAt("SHELF TRANSFER MIDPOINT", reference, reference_angle, middle_drift, middle_angle,
        1.5);
      RCLCPP_INFO(node_->get_logger(), "SHELF TRANSFER ADVANCE START");
    }
    Pose goal = hand;bool level = false;
    for (int attempt = 0; attempt < 3; ++attempt) {
      if (attempt > 0) {
        box = box_.fresh();hand = arm().getCurrentPose(tcp()).pose;
        relative = rotation(hand).inverse() * (point(box) - point(hand));
        relative_angle = rotation(hand).inverse() * rotation(box);
        aligned = nearestCubeRotation(rotation(box)) * relative_angle.inverse();
        syncHeldBox(box, hand);
      }
      goal = hand;goal.orientation.w = aligned.w();goal.orientation.x = aligned.x();
      goal.orientation.y = aligned.y();goal.orientation.z = aligned.z();
      const Eigen::Vector3d target = frontCenter() - aligned * relative;
      goal.position.x = target.x();goal.position.y = target.y();goal.position.z = target.z();
      RCLCPP_INFO(node_->get_logger(), "SHELF ALIGN START: correction %d/3", attempt + 1);
      if (attempt == 0) {
        if (!direct) {executeShelfTransfer(transfer.advance, relative, relative_angle);}
      } else {
        motion_.linear(goal, 0.01, LinearMode::normal, kExecJointMargin);
      }
      motion_.waitAt(&goal, 0.0003, 0.0015);box = box_.stable();safe();
      if (box_.tilt(box) < 0.00873 && (point(box) - frontCenter()).norm() < 0.001) {
        level = true;break;
      }
    }
    require(level, "Box not aligned at shelf front");
    double drift = 0, angle = 0;
    holdAt("SHELF ALIGNED", reference, reference_angle, drift, angle, 1.0);
    box = box_.fresh();hand = arm().getCurrentPose(tcp()).pose;syncHeldBox(box, hand);
    relative = rotation(hand).inverse() * (point(box) - point(hand));
    Eigen::Vector3d target = insertCenter() - aligned * relative;
    goal.position.x = target.x();goal.position.y = target.y();goal.position.z = target.z();
    RCLCPP_INFO(node_->get_logger(), "SHELF INSERT START: 120 mm into second shelf");
    motion_.linear(goal, 0.06, LinearMode::normal, kExecJointMargin);  // insert, 6 % (was 3 %)
    motion_.waitAt(&goal, 0.0003, 0.0015);
    box = box_.fresh();hand = arm().getCurrentPose(tcp()).pose;syncHeldBox(box, hand);
    // Test mode: seating needs box-shelf contacts, which Gazebo hides while the box is welded.
    if (right_weld_) {right_weld_->release();}
    const double descent_z = cell_.center.z() + 0.002;  // 2 mm above the resting centre
    goal.position.x = hand.position.x + cell_.center.x() - box.position.x;
    goal.position.y = hand.position.y + cell_.center.y() - box.position.y;
    goal.position.z = hand.position.z + descent_z - box.position.z;
    RCLCPP_INFO(node_->get_logger(), "SHELF DESCENT START: center z=%.4f", descent_z);
    motion_.linear(goal, 0.05, LinearMode::shelf_descent, kExecJointMargin);  // 5 % (was 2 %)
    motion_.waitAt(&goal, 0.0003, 0.0015);
    contacts_.setSeating(true);
    configureContacts(true, false, true);
    const auto before_relax = box_.fresh();gripper_.command(fc::kSeatRelax, true);
    box = box_.stable();hand = arm().getCurrentPose(tcp()).pose;
    RCLCPP_INFO(node_->get_logger(), "SHELF GRIP RELAX: shift=%.3f mm gap=%.3f mm",
      (point(box) - point(before_relax)).norm() * 1000, (box_.bottom(box) - cell_.surface) * 1000);
    require((point(box) - point(before_relax)).norm() < 0.003 &&
      box_.bottom(box) - cell_.surface > -0.0003, "Excessive shelf seating displacement");
    syncHeldBox(box, hand);
    // As on the left arm: relaxing the grip can let the box slide up to ~1.8 mm; re-centre the
    // still-held box over the target (2 mm above the board) before seating.
    for (int attempt = 1; attempt <= 2; ++attempt) {
      const double ex = cell_.center.x() - box.position.x;
      const double ey = cell_.center.y() - box.position.y;
      if (std::hypot(ex, ey) < 0.0003) {break;}
      RCLCPP_INFO(node_->get_logger(), "SHELF XY CORRECTION %d/2: error=%.3f mm (x=%.3f y=%.3f)",
        attempt, std::hypot(ex, ey) * 1000, ex * 1000, ey * 1000);
      goal = arm().getCurrentPose(tcp()).pose;
      goal.orientation.w = aligned.w();goal.orientation.x = aligned.x();
      goal.orientation.y = aligned.y();goal.orientation.z = aligned.z();
      goal.position.x += ex;goal.position.y += ey;
      motion_.linear(goal, 0.01, LinearMode::normal, kExecJointMargin);
      motion_.waitAt(&goal, 0.00015, 0.0015);
      box = box_.stable();hand = arm().getCurrentPose(tcp()).pose;syncHeldBox(box, hand);
    }
    bool seated = false;
    for (int step = 0; step < 10; ++step) {
      box = box_.fresh();const double gap = box_.bottom(box) - cell_.surface;
      RCLCPP_INFO(node_->get_logger(), "SHELF SEAT step=%d gap=%.3f mm contact=%d", step,
          gap * 1000, onShelf());
      require(gap > -0.0003 && box_.tilt(box) < 0.00873, "Shelf seating penetration/tilt too large");
      // As on the left arm: a corner touch can report contact while the face still
      // hovers. Count as seated only with contact AND a light press.
      if (onShelf() && gap <= -0.000001) {seated = true;break;}
      if (gap <= 0.0) {waitShelfSupport();seated = true;break;}
      goal = arm().getCurrentPose(tcp()).pose;
      goal.orientation.w = aligned.w();goal.orientation.x = aligned.x();
      goal.orientation.y = aligned.y();goal.orientation.z = aligned.z();
      goal.position.z -= std::min(0.0005, gap + 0.0001);
      motion_.linear(goal, 0.01, LinearMode::normal, kExecJointMargin);
      motion_.waitAt(&goal, 0.00015, 0.0015);
    }
    require(seated, "Shelf support not established in bounded steps");waitShelfSupport();
    if (right_weld_) {right_weld_->release();}  // no-op: already released before seating
    const auto release_reference = box_.fresh();
    RCLCPP_INFO(node_->get_logger(), "SHELF OPEN: verified target board, two-step opening");
    gripper_.command(0.021, false);waitShelfSupport();
    double release_slip = (point(box_.fresh()) - point(release_reference)).norm();
    gripper_.command(0.04, false);motion_.detachBox();
    box = box_.stable();
    release_slip = std::max(release_slip, (point(box) - point(release_reference)).norm());
    addBox(box);goal = arm().getCurrentPose(tcp()).pose;goal.position.z += task_.shelf_lift;
    RCLCPP_INFO(node_->get_logger(), "SHELF RETREAT CLEARANCE: raise %.0f mm with open gripper",
      task_.shelf_lift * 1000);
    motion_.linear(goal, 0.05, LinearMode::normal, kExecJointMargin);  // open-hand lift, 5 %
    motion_.waitAt(&goal, 0.001, 0.005);
    require(onShelf(), "Box lost shelf support during clearance lift");
    goal = arm().getCurrentPose(tcp()).pose;goal.position.y -= inward_ * 0.12;
    RCLCPP_INFO(node_->get_logger(),
        "SHELF RETREAT START: 120 mm at clearance height, no ready return");
    motion_.linear(goal, 0.10, LinearMode::normal, kExecJointMargin);
    motion_.waitAt(&goal);  // gripper open, above box
    const auto xy_error = [this](const Pose & b) {
        return std::hypot(b.position.x - cell_.center.x(), b.position.y - cell_.center.y());
      };
    const auto sim_start = node_->now();const auto wall_start = Wall::now();
    while ((node_->now() - sim_start).seconds() < fc::holdSeconds(3.0)) {
      require(Wall::now() - wall_start < 30s, "Shelf post-release clock timed out");
      box = box_.fresh();safe();
      release_slip = std::max(release_slip, (point(box) - point(release_reference)).norm());
      require(onShelf() && release_slip < 0.002 && xy_error(box) < 0.003 &&
        std::abs(box.position.z - cell_.center.z()) < 0.001 && box_.tilt(box) < 0.01745,
        "Shelf box shifted, tilted or lost target support after release");
      std::this_thread::sleep_for(100ms);
    }
    RCLCPP_INFO(node_->get_logger(),
      "RIGHT SHELF PLACE PASSED: box=(%.5f, %.5f, %.5f) xy_error=%.3f mm release_slip=%.3f mm tilt=%.3f deg",
      box.position.x, box.position.y, box.position.z, xy_error(box) * 1000,
      release_slip * 1000, box_.tilt(box) * 180 / M_PI);
    const double face_error = fc::upFaceError(rotation(box), up_face_);
    RCLCPP_INFO(node_->get_logger(), "UP FACE %s: face (%.0f, %.0f, %.0f) %.2f deg from up",
      face_error < fc::kUpFaceTolerance ? "KEPT" : "CHANGED", up_face_.x(), up_face_.y(),
      up_face_.z(), face_error * 180 / M_PI);
    require(!task_.keep_up_face || face_error < fc::kUpFaceTolerance,
      "Placed box rests on another face (keep_up_face)");
    // Do not leave the arm in front of the shelf: return to the ready (home) posture.
    RCLCPP_INFO(node_->get_logger(), "RIGHT RETURN HOME START");
    contacts_.setCarrying(false);  // released: the box resting in the shelf is expected
    park(arm());
    const auto parked_box = box_.fresh();
    require((point(parked_box) - point(box)).norm() < 0.001,
      "Shelf box moved while the right arm returned home");
    RCLCPP_INFO(node_->get_logger(), "RIGHT RETURN HOME PASSED");
  }

  void holdAt(
    const char * label, const Eigen::Vector3d & reference,
    const Eigen::Quaterniond & reference_angle, double & drift, double & angle,
    double seconds = 3.0)
  {
    const auto sim_start = node_->now();const auto wall_start = Wall::now();
    seconds = fc::holdSeconds(seconds);
    Pose last_box, last_hand;
    while ((node_->now() - sim_start).seconds() < seconds) {
      require(Wall::now() - wall_start < 30s, "Right carry hold clock timed out");safe();
      const auto box = box_.fresh();const auto hand = arm().getCurrentPose(tcp()).pose;
      last_box = box;last_hand = hand;
      drift = std::max(drift,
          (rotation(hand).inverse() * (point(box) - point(hand)) - reference).norm());
      angle = std::max(angle,
          reference_angle.angularDistance(rotation(hand).inverse() * rotation(box)));
      if (!(drift < 0.005 && angle < 0.0873)) {gripReport(label, box, hand, reference,
          reference_angle);}
      require(drift < 0.005 && angle < 0.0873,
          std::string(label) + ": right grasp slipped or rotated");
      require(welded() || contacts_.fingersFresh(1s),
        "Missing physical finger contact during carry hold");
      std::this_thread::sleep_for(100ms);
    }
    RCLCPP_INFO(node_->get_logger(), "%s HOLD PASSED: drift=%.3f mm angle=%.3f deg", label,
      drift * 1000, angle * 180 / M_PI);
    gripReport(std::string(label) + " HOLD END", last_box, last_hand, reference, reference_angle);
  }

  // Diagnosis: box offset from its grasp reference in the hand frame, rotation, finger state.
  // Offsets that vanish at rest are measurement lag; a growing finger opening means the fingers
  // are pushed apart (weak squeeze); a lasting offset at constant fingers is a friction slip.
  void gripReport(const std::string & label, const Pose & box, const Pose & hand,
    const Eigen::Vector3d & reference, const Eigen::Quaterniond & reference_angle)
  {
    const Eigen::Quaterniond hand_inverse = rotation(hand).inverse();
    const Eigen::Vector3d offset = hand_inverse * (point(box) - point(hand)) - reference;
    const Eigen::AngleAxisd turn(reference_angle.inverse() * (hand_inverse * rotation(box)));
    const Eigen::Vector3d axis = turn.angle() > 1e-6 ? turn.axis() : Eigen::Vector3d::Zero();
    const auto f = gripper_.fingerState();
    RCLCPP_WARN(node_->get_logger(),
      "GRIP DIAG %s: offset_hand=(%.2f, %.2f, %.2f) mm |%.2f| angle=%.2f deg axis_hand=(%.2f, "
      "%.2f, %.2f) fingers=%.2f/%.2f mm effort=%.1f/%.1f", label.c_str(), offset.x() * 1000,
      offset.y() * 1000, offset.z() * 1000, offset.norm() * 1000, turn.angle() * 180 / M_PI,
      axis.x(), axis.y(), axis.z(), f[0] * 1000, f[1] * 1000, f[2], f[3]);
    RCLCPP_WARN(node_->get_logger(), "CONTACT DIAG %s: %s", label.c_str(),
      contacts_.fingerContactSummary(point(box)).c_str());
  }

  void safe()
  {
    require(!contacts_.carryContact() && !contacts_.unexpected() &&
      !contacts_.robotTouched("TABLE") && !contacts_.robotTouched("SHELF"),
      "Unexpected physical contact");
  }
  bool onTable()
  {
    const auto table = contacts_.surfaceBox("TABLE");
    return Wall::now() - table.wall < 1s &&
           node_->now().nanoseconds() - table.sim < 250000000;
  }
  void waitTableSupport()
  {
    const double rest_z = world_->handoffCell().center.z();
    const auto end = Wall::now() + 10s;int64_t since = -1;
    int no_contact = 0, bad_height = 0, samples = 0;double last_dz = 0;
    while (Wall::now() < end) {
      safe();const auto box = box_.fresh();const auto now = node_->now().nanoseconds();
      ++samples;last_dz = box.position.z - rest_z;
      if (!onTable()) {++no_contact;}
      if (std::abs(last_dz) > 0.001) {++bad_height;}
      if (!onTable() || std::abs(box.position.z - rest_z) > 0.001) {since = -1;} else if (since < 0) {
        since = now;
      } else if (now - since > fc::holdNanoseconds(0.5)) {return;}
      std::this_thread::sleep_for(100ms);
    }
    const auto table = contacts_.surfaceBox("TABLE");const auto support = contacts_.support();
    const auto age = [](const fc::ContactStamp & c) {
        return c.seen ? std::chrono::duration<double>(Wall::now() - c.wall).count() : -1.0;
      };
    RCLCPP_ERROR(node_->get_logger(),
      "TABLE SUPPORT DIAG: samples=%d no_contact=%d bad_height=%d last dz=%.3f mm; last table "
      "sensor box contact %.1f s ago, last box sensor support %.1f s ago (-1 = never)", samples,
      no_contact, bad_height, last_dz * 1000, age(table), age(support));
    throw std::runtime_error("Table support not verified before right pickup");
  }
  const std::vector<double> ready_joints_{0, -0.785, 0, -2.356, 0, 1.571, 0.785};

  moveit::core::RobotStatePtr parkingStart(Group & group)
  {
    auto state = group.getCurrentState(2.0);
    require(static_cast<bool>(state), "Parking start state unavailable");
    const auto * joints = state->getJointModelGroup(group.getName());
    // Recover only from numeric overshoot at a simulated joint stop.
    constexpr double roundoff = 0.00001;
    for (const auto & name : joints->getVariableNames()) {
      const auto & bounds = state->getRobotModel()->getVariableBounds(name);
      const double position = state->getVariablePosition(name);
      const double bounded = std::clamp(position, bounds.min_position_, bounds.max_position_);
      require(std::abs(position - bounded) <= roundoff, "Parking start exceeds joint bounds");
      if (position != bounded) {
        RCLCPP_INFO(node_->get_logger(), "PARK START ROUNDOFF: %s %.9f -> %.9f",
          name.c_str(), position, bounded);
        state->setVariablePosition(name, bounded);
      }
    }
    state->update();
    return state;
  }

  Group::Plan planPark(Group & group, const moveit::core::RobotState * raised = nullptr)
  {
    group.setMaxVelocityScalingFactor(task_.free_velocity);  // left arm parks empty
    group.setMaxAccelerationScalingFactor(task_.free_acceleration);
    group.setPlanningTime(10);
    group.setGoalJointTolerance(0.001);
    require(group.setJointValueTarget(ready_joints_), "Invalid parking target");
    Group::Plan plan;
    const int attempts = raised ? 6 : 3;
    for (int i = 0; i < attempts; ++i) {
      if (raised) {
        group.setStartState(*raised);
      } else {
        group.setStartState(*parkingStart(group));
      }
      if (group.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS) {return plan;}
    }
    throw std::runtime_error("Arm parking failed to find a collision-checked route");
  }

  void waitParkingJoints(Group & group, const std::vector<double> & target)
  {
    auto previous = group.getCurrentJointValues();int calm = 0;const auto end = Wall::now() + 20s;
    while (Wall::now() < end) {
      safe();std::this_thread::sleep_for(100ms);  // with 0.0001 rad: same 1 mrad/s criterion
      auto state = group.getCurrentState(2.0);
      require(static_cast<bool>(state), "Parking state stale");
      std::vector<double> current;state->copyJointGroupPositions(group.getName(), current);
      require(current.size() == 7 && previous.size() == 7, "Parking state incomplete");
      double delta = 0, error = 0;
      for (size_t i = 0; i < 7; ++i) {
        delta = std::max(delta, std::abs(current[i] - previous[i]));
        error = std::max(error, std::abs(current[i] - target[i]));
      }
      calm = delta < 0.0001 && error < 0.001 ? calm + 1 : 0;previous = current;
      if (calm >= 3) {return;}
    }
    throw std::runtime_error("Arm failed to settle at parking waypoint");
  }

  void park(Group & group)
  {
    const auto plan = planPark(group);
    safe();
    require(group.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS,
      "Arm parking execution failed");
    waitParkingJoints(group, ready_joints_);
  }

  void parkLeftAfterPlacement(Group & left)
  {
    const fc::ArmNames left_names("left");
    safe();
    const auto start = parkingStart(left);
    planning_scene::PlanningScene scene(left.getRobotModel());
    require(scene.setPlanningSceneMsg(motion_.sceneSnapshot()), "Left parking scene import failed");
    const auto * group = start->getJointModelGroup(left_names.group);
    const auto * tcp_link = start->getLinkModel(left_names.tcp);
    Eigen::Isometry3d target = start->getGlobalLinkTransform(tcp_link);
    target.translation().z() += 0.08;
    auto state = *start;
    std::vector<moveit::core::RobotStatePtr> path;
    const auto valid = [&scene, &left_names](moveit::core::RobotState * sample,
      const moveit::core::JointModelGroup * joints, const double * values) {
        sample->setJointGroupPositions(joints, values);
        sample->update();
        return sample->satisfiesBounds(joints) && !scene.isStateColliding(*sample, left_names.group);
      };
    const double fraction = moveit::core::CartesianInterpolator::computeCartesianPath(
      &state, group, path, tcp_link, target, true, moveit::core::MaxEEFStep(0.001),
      moveit::core::CartesianPrecision{}, valid, kinematics::KinematicsQueryOptions());
    require(fraction >= 0.999 && path.size() >= 2, "Incomplete left parking lift");
    robot_trajectory::RobotTrajectory lift(left.getRobotModel(), group);
    const auto & names = group->getVariableNames();
    for (size_t i = 0; i < path.size(); ++i) {
      if (i > 0) {
        for (const auto & name : names) {
          require(std::abs(path[i]->getVariablePosition(name) -
            path[i - 1]->getVariablePosition(name)) < 0.02, "Joint jump in left parking lift");
        }
      }
      lift.addSuffixWayPoint(*path[i], 0);
    }
    trajectory_processing::TimeOptimalTrajectoryGeneration timing(0.00001, 0.01, 0.000001);
    require(timing.computeTimeStamps(lift, fc::speed(0.08), fc::speed(0.08)), "Left parking lift timing failed");
    for (size_t i = 0; i < lift.getWayPointCount(); ++i) {
      require(!scene.isStateColliding(lift.getWayPoint(i), left_names.group),
        "Timed left parking lift is not collision-free");
    }
    const auto & raised = lift.getLastWayPoint();
    const auto & endpoint = raised.getGlobalLinkTransform(tcp_link);
    require((endpoint.translation() - target.translation()).norm() < 0.0005 &&
      Eigen::Quaterniond(endpoint.rotation()).angularDistance(Eigen::Quaterniond(
        target.rotation())) <
      0.005, "Left parking lift misses endpoint");
    const auto parking = planPark(left, &raised);
    std::vector<double> raised_joints;
    raised.copyJointGroupPositions(group, raised_joints);
    moveit_msgs::msg::RobotTrajectory motion;
    lift.getRobotTrajectoryMsg(motion);
    RCLCPP_INFO(node_->get_logger(), "LEFT PARK TWO-STAGE PLAN PASSED: lift=80 mm");
    safe();
    require(left.execute(motion) == moveit::core::MoveItErrorCode::SUCCESS,
      "Left parking lift execution failed");
    waitParkingJoints(left, raised_joints);
    safe();
    require(left.execute(parking) == moveit::core::MoveItErrorCode::SUCCESS,
      "Left park execution after lift failed");
    waitParkingJoints(left, ready_joints_);
    left.setStartStateToCurrentState();
  }
  // Box-vs-link collision allowances for planning: right fingers (pickup and carry),
  // tabletop support, target shelf support. Left hand links always stay checked.
  void configureContacts(
    bool allow_right, bool allow_table_support = true,
    bool allow_shelf_support = false)
  {
    const fc::ArmNames left_names("left");
    motion_.setBoxCollisions({
      {"table_link", allow_table_support},
      {world_->targetShelf().link(), allow_shelf_support},
      {left_names.left_finger, false}, {left_names.right_finger, false}, {left_names.hand, false},
      {names_.left_finger, allow_right}, {names_.right_finger, allow_right},
      {names_.hand, false}});
  }
  double wristMargin(const moveit::core::RobotState & state)
  {
    const std::string wrist = "right_fr3v2_joint7";
    const auto & bounds = state.getRobotModel()->getVariableBounds(wrist);
    const double angle = state.getVariablePosition(wrist);
    return std::min(angle - bounds.min_position_, bounds.max_position_ - angle);
  }
  // Joint-limit margins. Execution requires kExecJointMargin on every waypoint (the pickup
  // descent/lift via LinearMode::pickup, the in-shelf motions explicitly). Planning probes
  // require the larger kPlanJointMargin, so the measured start state (a few mrad away from the
  // planned one) cannot push an accepted candidate below the execution margin.
  static constexpr double kExecJointMargin = 0.05;
  // Shelf turn and advance speed scale: 10 % (was 6 %); the box is monitored at 100 Hz.
  // Rehearsed carry paths keep a little more than the 0.05 rad the executed fine paths need:
  // the real box sits slightly differently in the hand than in the rehearsal.
  static constexpr double kCarryProbeMargin = 0.06;
  static constexpr double kPlanJointMargin = 0.07;
  // Table pickup grasp. Pitched hand-off: a 20 deg pitched-down side grasp (the box is then
  // placed in the shelf with the same grasp - no roll about the finger axis); approached
  // horizontally from 12 cm. Directions in the order of the offline map's margins. Otherwise,
  // or if none is feasible, the former top-down grasp approached from 12 cm above.
  Group::Plan choosePickup(const Pose & box, Pose & pick, Pose & pre)
  {
    pickup_box_ = box;
    const auto set = [](Pose & pose, const Eigen::Quaterniond & q) {
        pose.orientation.w = q.w();pose.orientation.x = q.x();
        pose.orientation.y = q.y();pose.orientation.z = q.z();
      };
    // Pedestal: level side grasps first (from the robots' side, -x, then the arm's own side),
    // then 20 deg pitched ones; pitched hand-off: 20 deg only.
    const bool on_pedestal = task_.table_transfer == "pedestal";
    std::vector<double> pitches;
    // Rule (user, 2026-11-30): never hold the box tilted - level side grasps only.
    if (on_pedestal) {pitches = {0.0};}
    for (const double pitch_deg : pitches) {
      const double a = pitch_deg * M_PI / 180.0;
      for (const auto & [name, dir] : on_pedestal ?
          std::vector<std::pair<const char *, Eigen::Vector3d>>{
            {"-x", -Eigen::Vector3d::UnitX()}, {"-y", -Eigen::Vector3d::UnitY()},
            {"+x", Eigen::Vector3d::UnitX()}, {"+y", Eigen::Vector3d::UnitY()}} :
          std::vector<std::pair<const char *, Eigen::Vector3d>>{
            {"+x", Eigen::Vector3d::UnitX()}, {"-x", -Eigen::Vector3d::UnitX()},
            {"-y", -Eigen::Vector3d::UnitY()}, {"+y", Eigen::Vector3d::UnitY()}})
      {
        const Eigen::Vector3d approach = std::cos(a) * dir - std::sin(a) * Eigen::Vector3d::UnitZ();
        pick = box;
        set(pick, fc::handFrame(approach, Eigen::Vector3d::UnitZ().cross(dir)));
        pre = pick;pre.position.x -= 0.12 * dir.x();pre.position.y -= 0.12 * dir.y();
        try {
          auto plan = planPickupApproach(pre, pick);
          RCLCPP_INFO(node_->get_logger(),
            "RIGHT PICK GRASP: side %s, pitched %.0f deg down, 120 mm horizontal approach", name,
            pitch_deg);
          return plan;
        } catch (const std::exception & error) {
          RCLCPP_WARN(node_->get_logger(), "RIGHT PICK GRASP side %s rejected: %s", name,
            error.what());
        }
      }
    }
    if (!pitches.empty()) {
      RCLCPP_WARN(node_->get_logger(), "RIGHT PICK GRASP: no side grasp; top-down");
    }
    pick = box;const double half = std::sqrt(0.5);
    pick.orientation.x = half;pick.orientation.y = half;
    pick.orientation.z = 0;pick.orientation.w = 0;
    pre = pick;pre.position.z += 0.12;
    return planPickupApproach(pre, pick);
  }

  Group::Plan planPickupApproach(const Pose & pre, const Pose & pick)
  {
    // Owned by a shared_ptr: the carry rehearsal derives diff scenes from it.
    const auto scene_ptr = std::make_shared<planning_scene::PlanningScene>(arm().getRobotModel());
    auto & scene = *scene_ptr;
    require(scene.setPlanningSceneMsg(motion_.sceneSnapshot()), "Pickup probe scene import failed");
    auto & acm = scene.getAllowedCollisionMatrixNonConst();
    acm.setEntry("target_box", names_.left_finger, true);
    acm.setEntry("target_box", names_.right_finger, true);
    const auto * group = scene.getRobotModel()->getJointModelGroup(names_.group);
    const auto valid = motion_.collisionCheck(scene, kPlanJointMargin);
    Eigen::Isometry3d target = Eigen::Isometry3d::Identity();
    target.translation() = point(pre);
    target.linear() = rotation(pre).toRotationMatrix();
    for (int attempt = 0; attempt < 12; ++attempt) {
      auto state = scene.getCurrentState();
      if (attempt > 0) {state.setToRandomPositions(group);}
      if (!state.setFromIK(group, target, tcp(), 0.08, valid)) {continue;}
      std::vector<moveit::core::RobotStatePtr> path;
      if (!motion_.checkedFinePath(scene, state, pick, path, kPlanJointMargin)) {continue;}
      {
        // As on the left arm's pick: rehearse, with the box attached at the grasp, the 8 cm
        // lift and the 10 cm clearance raise that follow before choosing this candidate.
        Eigen::Isometry3d lifted = path.back()->getGlobalLinkTransform(tcp());
        lifted.translation().z() += 0.08;
        Eigen::Isometry3d raised = lifted;raised.translation().z() += 0.10;
        std::string why;
        if (!motion_.probeCarryPath(scene_ptr, *path.back(), &pickup_box_, task_.box_size,
          {lifted, raised}, {}, kExecJointMargin, why))
        {
          RCLCPP_INFO(node_->get_logger(), "RIGHT PICK candidate %d rejected: %s", attempt + 1,
            why.c_str());
          continue;
        }
      }
      std::vector<double> joints;
      state.copyJointGroupPositions(group, joints);
      if (!arm().setJointValueTarget(joints)) {continue;}
      // As on the left arm: replan the same (nearby) candidate before falling back to a
      // random IK seed, which tends to give low joint margins and long reconfigurations.
      // As on the left arm: up to 3 plans to the same posture, the shortest is executed,
      // planned around the box inflated by approach_box_padding (restored afterwards).
      Group::Plan plan;int planned = 0;
      motion_.addBox(pickup_box_, task_.box_size + 2 * task_.approach_box_padding);
      for (int replan = 0; replan < 6 && planned < 3; ++replan) {
        arm().setStartStateToCurrentState();
        Group::Plan candidate;
        if (arm().plan(candidate) == moveit::core::MoveItErrorCode::SUCCESS) {
          if (planned == 0 || fc::ArmMotion::planDuration(candidate) < fc::ArmMotion::planDuration(plan)) {plan = candidate;}
          ++planned;
        } else {
          RCLCPP_WARN(node_->get_logger(),
            "RIGHT PICK REPLAN %d/6: candidate=%d plan rejected", replan + 1, attempt + 1);
        }
      }
      motion_.addBox(pickup_box_, task_.box_size);
      if (planned == 0) {continue;}
      double minimum = jointLimitMargin(state, group);
      double wrist = wristMargin(state);
      for (const auto & waypoint : path) {
        minimum = std::min(minimum, jointLimitMargin(*waypoint, group));
        wrist = std::min(wrist, wristMargin(*waypoint));
      }
      RCLCPP_INFO(node_->get_logger(),
        "RIGHT PICK PROBE PASSED: candidate=%d joint margin=%.4f rad joint7 margin=%.4f rad",
        attempt + 1, minimum, wrist);
      motion_.reportClearance(plan, "RIGHT PICK APPROACH");
      return plan;
    }
    throw std::runtime_error("No collision-checked pickup with sufficient joint margin");
  }

  rclcpp::Node::SharedPtr node_;
  fc::ArmNames names_;
  fc::TaskConfig task_;
  fc::BoxTracker box_;
  fc::Gripper gripper_;
  fc::ContactMonitor contacts_;
  fc::ArmMotion motion_;
  std::unique_ptr<fc::WorldModel> world_;
  fc::Cell cell_;
  double inward_ = 1.0;
  std::atomic<bool> monitor_shelf_{false};
  std::unique_ptr<fc::BoxWeld> left_weld_, right_weld_;  // rigid_grasp test mode only
  Eigen::Vector3d up_face_ = Eigen::Vector3d::UnitZ();  // box-frame face up at the pick
  Pose pickup_box_;  // box being approached (for the padded approach planning)
};
}  // namespace

namespace fr3_cooperative_control
{
class RightTransfer::Impl : public RightTablePick
{
public:
  using RightTablePick::RightTablePick;
};

RightTransfer::RightTransfer(rclcpp::Node::SharedPtr node)
: impl_(std::make_unique<Impl>(std::move(node)))
{
}

RightTransfer::~RightTransfer() = default;

void RightTransfer::run(const std::string & stage, bool left_placed)
{
  impl_->run(stage, left_placed);
}
}  // namespace fr3_cooperative_control
