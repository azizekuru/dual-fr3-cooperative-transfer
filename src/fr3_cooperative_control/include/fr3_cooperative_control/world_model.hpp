// World geometry (table, shelves, boards, posts) read from the MoveIt robot model, plus the
// task cells derived from it. No coordinates are hard-coded in the task nodes.
#pragma once

#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <moveit/robot_model/robot_model.hpp>
#include <rclcpp/rclcpp.hpp>

namespace fr3_cooperative_control
{

// Axis-aligned box in the world frame.
struct WorldBox
{
  Eigen::Vector3d center = Eigen::Vector3d::Zero();
  Eigen::Vector3d size = Eigen::Vector3d::Zero();
  double top() const {return center.z() + 0.5 * size.z();}
  double bottom() const {return center.z() - 0.5 * size.z();}
};

struct Shelf
{
  std::string name;                 // e.g. "shelf_2" (link "shelf_2_link")
  Eigen::Vector3d origin = Eigen::Vector3d::Zero();
  std::vector<WorldBox> boards;     // ordered bottom (level 1) to top
  std::vector<WorldBox> posts;
  std::string link() const {return name + "_link";}
  // Collision name of a board as it appears in Gazebo contact messages.
  std::string boardCollision(int level) const
  {
    return name + "_level_" + std::to_string(level) + "_collision";
  }
  const WorldBox & board(int level) const;
  // +1 if the shelf interior lies towards +y from the robots (y = 0), else -1.
  double inward() const {return origin.y() >= 0 ? 1.0 : -1.0;}
  // Board edge facing the robots.
  double frontY() const;
};

// A place where the box rests: its centre and the supporting surface height.
struct Cell
{
  Eigen::Vector3d center = Eigen::Vector3d::Zero();  // resting box centre
  double surface = 0.0;                              // supporting surface (board/table top)
};

struct TaskConfig
{
  std::string source_shelf = "shelf_1";
  int source_level = 2;
  std::string target_shelf = "shelf_2";
  int target_level = 2;
  double source_dx = 0.0;    // box x offset from the board centre (slot), source cell
  double target_dx = 0.0;    // same for the target cell
  double handoff_x = 0.0;    // box centre on the table, world frame
  double handoff_y = 0.05;
  // Hand-off pedestal on the table (0 = none): the box rests on its top, so both arms can use
  // side grasps there (the hand hangs beside the pedestal instead of hitting the tabletop).
  double pedestal_height = 0.0, pedestal_size = 0.06;
  double cell_inset = 0.03;  // box centre behind the board's front edge
  double box_size = 0.04;
  double gazebo_z_offset = 0.05;  // Gazebo world z minus MoveIt world z
  double speed_scale = 1.0;       // test mode: multiplies every motion speed (capped at 1.0)
  bool rigid_grasp = false;       // test mode: weld the box to the hand while grasped
  std::string verify = "full";    // "fast": shorter hold/observation windows (common.hpp)
  // Vertical lift inside a shelf cell (pick lift, insert height, open-hand retreat). The
  // compartment cells are 0.155 m high, so their layout uses 0.04 m.
  double shelf_lift = 0.08;
  // Planned (OMPL/TOTG) motion speeds, as MoveIt velocity/acceleration scaling factors.
  // Box-free moves: full velocity. Carrying: the box pivots about the finger contact line
  // under acceleration (13 deg at 0.20), so only the velocity is raised; acceleration stays at
  // the validated 0.10. Short precise/contact moves keep their own fixed scales.
  double free_velocity = 0.7, free_acceleration = 0.40;  // 1.0 overshot joint4's limit
  double carry_velocity = 0.30, carry_acceleration = 0.10;
  double carry_angular_velocity = 0.8;  // rad/s TCP turn-rate cap while holding the box
  double carry_linear_velocity = 0.30;  // m/s TCP speed cap while holding the box
  // Table hand-off grasp: "pitched" (20 deg pitched-down side grasp kept from shelf to table
  // and table to shelf: no roll), "topdown" (turn during the transfer), "side" (former).
  std::string table_transfer = "pitched";
  // The face that is up when an arm picks the box stays up through every plan (candidates that
  // would turn the box onto another face are rejected, fallbacks included) and is checked after
  // each placement. false: the former behaviour (any resting face accepted).
  bool keep_up_face = true;
  // Right arm transfer to the shelf front: "ik" (as the left arm to the hand-off: closest IK
  // posture, hand turned about the vertical only, best of 3 plans by execution time) with the
  // former randomized two-stage search as fallback; "search": that search only.
  std::string shelf_approach = "ik";
  // Free approach to the box (both arms): plan with the box inflated by this much on every
  // side, so the route keeps that distance (planned routes passed 2.6-11 mm from it, once
  // touching it). The short final approach and the diagnosis use the real box.
  double approach_box_padding = 0.025;
  // Gazebo collision name of the target board ("" = "<shelf>_level_<level>_collision").
  std::string target_support_collision;

  static TaskConfig fromParameters(const rclcpp::Node & node);
};

class WorldModel
{
public:
  WorldModel(const moveit::core::RobotModelConstPtr & model, const TaskConfig & task);

  const TaskConfig & task() const {return task_;}
  const WorldBox & table() const {return table_;}
  const std::vector<Shelf> & shelves() const {return shelves_;}
  const Shelf & shelf(const std::string & name) const;

  double boxHalf() const {return 0.5 * task_.box_size;}
  double boxHalfDiagonal() const;

  Cell shelfCell(const std::string & shelf, int level) const;
  // Cell `dx` metres sideways from the board centre and `inset` metres behind the front edge.
  Cell shelfCell(const std::string & shelf, int level, double dx, double inset) const;
  Cell tableCell(double x, double y) const;
  Cell sourceCell() const
  {
    return shelfCell(task_.source_shelf, task_.source_level, task_.source_dx, task_.cell_inset);
  }
  Cell targetCell() const
  {
    return shelfCell(task_.target_shelf, task_.target_level, task_.target_dx, task_.cell_inset);
  }
  const Shelf & sourceShelf() const {return shelf(task_.source_shelf);}
  Cell handoffCell() const;
  const Shelf & targetShelf() const {return shelf(task_.target_shelf);}

  // Table footprint grown by `margin` (x/y only).
  bool overTable(const Eigen::Vector3d & p, double margin) const;

private:
  TaskConfig task_;
  WorldBox table_;
  std::vector<Shelf> shelves_;
};

}  // namespace fr3_cooperative_control
