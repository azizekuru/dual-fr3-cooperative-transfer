// Offline regression test (no Gazebo, no move_group): an incomplete fine path must be
// reported by ArmMotion::checkedFinePath(report=true) without crashing. The diagnosis used to
// read link transforms of a RobotState whose transforms were not updated, which trips MoveIt's
// checkLinkTransforms() assertion (SIGABRT, seen once in Gazebo).
#include <cstdio>
#include <memory>
#include <vector>

#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#include <rclcpp/rclcpp.hpp>

#include "fr3_cooperative_control/arm_motion.hpp"

namespace fc = fr3_cooperative_control;

namespace
{
const std::vector<double> kReady{0, -0.785, 0, -2.356, 0, 1.571, 0.785};

// One case: from the ready posture, a straight TCP move by `offset` (world frame) that cannot be
// completed. Returns true if checkedFinePath returned false (and we are still alive).
bool incompleteCase(fc::ArmMotion & motion, const planning_scene::PlanningScene & scene,
  const fc::ArmNames & arm, const Eigen::Vector3d & offset, const char * name)
{
  auto start = scene.getCurrentState();
  start.update();
  const Eigen::Isometry3d tcp = start.getGlobalLinkTransform(arm.tcp);
  fc::Pose target;
  target.position.x = tcp.translation().x() + offset.x();
  target.position.y = tcp.translation().y() + offset.y();
  target.position.z = tcp.translation().z() + offset.z();
  const Eigen::Quaterniond q(tcp.rotation());
  target.orientation.w = q.w();target.orientation.x = q.x();
  target.orientation.y = q.y();target.orientation.z = q.z();
  std::vector<moveit::core::RobotStatePtr> path;
  const bool complete = motion.checkedFinePath(scene, start, target, path, 0.05, true);
  std::printf("CASE %s: checkedFinePath returned %s with %zu points\n", name,
    complete ? "true (unexpected)" : "false", path.size());
  return !complete;
}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("fine_path_diagnosis_test",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  robot_model_loader::RobotModelLoader loader(node, "robot_description");
  const auto model = loader.getModel();
  if (!model) {std::printf("FAIL: robot model unavailable\n");return 2;}
  planning_scene::PlanningScene scene(model);
  auto & state = scene.getCurrentStateNonConst();
  state.setToDefaultValues();
  state.setJointGroupPositions("arm_1", kReady);
  state.setJointGroupPositions("arm_2", kReady);
  state.update();
  bool ok = true;
  for (const std::string side : {"left", "right"}) {
    const fc::ArmNames arm(side);
    fc::ArmMotion motion(node, arm, fc::MotionProfile{});
    // Out of reach, so the path stops part-way and the diagnosis runs on path.back().
    // (Not "down through the table": the fine path checks the arm group's links only.)
    ok = incompleteCase(motion, scene, arm, Eigen::Vector3d(0, 0, 1.5), (side + " up").c_str()) && ok;
    ok = incompleteCase(motion, scene, arm, Eigen::Vector3d(0, side == "left" ? -1.5 : 1.5, 0),
      (side + " out of reach").c_str()) && ok;
  }
  std::printf(ok ? "PASS: incomplete fine paths reported without crashing\n" :
    "FAIL: an incomplete path was reported as complete\n");
  rclcpp::shutdown();
  return ok ? 0 : 1;
}
