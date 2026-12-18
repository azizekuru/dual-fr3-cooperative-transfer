// Shared aliases and small helpers for the FR3 cooperative transfer nodes.
#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>
#include <cmath>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose.hpp>
#include <rclcpp/rclcpp.hpp>

namespace fr3_cooperative_control
{

using Pose = geometry_msgs::msg::Pose;
using Wall = std::chrono::steady_clock;

inline void require(bool value, const std::string & message)
{
  if (!value) {throw std::runtime_error(message);}
}

inline Eigen::Vector3d point(const Pose & p) {return {p.position.x, p.position.y, p.position.z};}

inline Eigen::Quaterniond rotation(const Pose & p)
{
  return {p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z};
}

// Process-wide test speed factor (launch argument speed_scale, default 1.0). Every MoveIt
// velocity/acceleration scale and every TOTG scale goes through speed(); fine-path selection
// still uses the unscaled value, so path checks are unchanged.
inline double & speedScaleStorage()
{
  static double value = 1.0;
  return value;
}
inline void setSpeedScale(double value) {speedScaleStorage() = value > 0 ? value : 1.0;}
inline double speed(double scale) {return std::min(1.0, scale * speedScaleStorage());}

// Diagnosis log of a monitored carry: box-in-hand angle/drift next to the hand's own speed.
// Angles that track the hand's angular speed and vanish at rest are pose-timing lag; a step
// that persists after the hand slows down is a real rotation of the box in the grasp.
class CarryTrace
{
public:
  CarryTrace(rclcpp::Node::SharedPtr node, std::string label)
  : node_(std::move(node)), label_(std::move(label)), start_(node_->now()) {}
  void sample(const geometry_msgs::msg::Pose & hand, double drift, double angle)
  {
    const auto now = node_->now();
    const Eigen::Vector3d p(hand.position.x, hand.position.y, hand.position.z);
    const Eigen::Quaterniond q(hand.orientation.w, hand.orientation.x, hand.orientation.y,
      hand.orientation.z);
    double v = 0, w = 0;
    if (has_last_) {
      const double dt = (now - last_time_).seconds();
      if (dt > 1e-4) {v = (p - last_p_).norm() / dt;w = last_q_.angularDistance(q) / dt;}
    }
    RCLCPP_INFO(node_->get_logger(),
      "CARRY TRACE %s t=%.2f angle=%.2f deg drift=%.2f mm hand_v=%.3f m/s hand_w=%.3f rad/s",
      label_.c_str(), (now - start_).seconds(), angle * 180 / M_PI, drift * 1000, v, w);
    has_last_ = true;last_time_ = now;last_p_ = p;last_q_ = q;
  }

private:
  rclcpp::Node::SharedPtr node_;
  std::string label_;
  rclcpp::Time start_, last_time_;
  bool has_last_ = false;
  Eigen::Vector3d last_p_ = Eigen::Vector3d::Zero();
  Eigen::Quaterniond last_q_ = Eigen::Quaterniond::Identity();
};

// Verification mode (launch argument verify, default "full"). "fast" shortens every hold,
// support and post-release observation window (no check is removed): x0.2, at least 0.3 s.
inline bool & verifyFastStorage()
{
  static bool value = false;
  return value;
}
inline void setVerifyMode(const std::string & mode) {verifyFastStorage() = mode == "fast";}
inline double holdSeconds(double seconds)
{
  return verifyFastStorage() ? std::max(0.3, 0.2 * seconds) : seconds;
}
inline int64_t holdNanoseconds(double seconds)
{
  return static_cast<int64_t>(holdSeconds(seconds) * 1e9);
}

// "Same face up" rule: the box-frame face normal that points up for a box orientation (snapped
// to the nearest of the six), and how far that face normal is from world up (rad) for another
// orientation - e.g. one a planned grasp/hand target would give the carried box.
inline Eigen::Vector3d upFace(const Eigen::Quaterniond & box)
{
  const Eigen::Vector3d up = box.inverse() * Eigen::Vector3d::UnitZ();
  Eigen::Index i = 0;up.cwiseAbs().maxCoeff(&i);
  Eigen::Vector3d face = Eigen::Vector3d::Zero();face[i] = up[i] > 0 ? 1.0 : -1.0;
  return face;
}
inline double upFaceError(const Eigen::Quaterniond & box, const Eigen::Vector3d & face)
{
  return std::acos(std::clamp((box * face).z(), -1.0, 1.0));
}
constexpr double kUpFaceTolerance = 0.0524;  // 3 deg

// Nearest of the 24 axis-aligned cube orientations (a cube may rest on any face).
inline Eigen::Quaterniond nearestCubeRotation(const Eigen::Quaterniond & current)
{
  std::array<int, 3> order = {0, 1, 2};double best_error = 10;
  Eigen::Quaterniond best = current;
  do {
    for (int signs = 0; signs < 8; ++signs) {
      Eigen::Matrix3d matrix = Eigen::Matrix3d::Zero();
      for (int column = 0; column < 3; ++column) {
        matrix(order[column], column) = signs & (1 << column) ? -1.0 : 1.0;
      }
      if (matrix.col(0).cross(matrix.col(1)).dot(matrix.col(2)) < 0.5) {continue;}
      Eigen::Quaterniond q(matrix);const double error = q.angularDistance(current);
      if (error < best_error) {best_error = error;best = q;}
    }
  } while (std::next_permutation(order.begin(), order.end()));
  return best;
}

// Hand (TCP) orientation from its approach axis (hand z) and finger opening axis (hand y).
inline Eigen::Quaterniond handFrame(const Eigen::Vector3d & approach, const Eigen::Vector3d & fingers)
{
  Eigen::Matrix3d r;
  r.col(2) = approach.normalized();
  r.col(1) = fingers.normalized();
  r.col(0) = r.col(1).cross(r.col(2));
  return Eigen::Quaterniond(r);
}

// A collision-checked fine Cartesian path could not be built (incomplete, joint jump or margin).
class FinePathRejected : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

// Arm naming used by the FR3 duo description: side = "left" | "right".
struct ArmNames
{
  explicit ArmNames(const std::string & side_name)
  : side(side_name),
    group(side_name == "left" ? "arm_1" : "arm_2"),
    tcp(side_name + "_fr3v2_hand_tcp"),
    hand(side_name + "_fr3v2_hand"),
    left_finger(side_name + "_fr3v2_leftfinger"),
    right_finger(side_name + "_fr3v2_rightfinger"),
    finger_joint_prefix(side_name + "_fr3v2_finger_joint")
  {
    if (side_name != "left" && side_name != "right") {
      throw std::invalid_argument("Arm side must be 'left' or 'right'");
    }
  }
  std::string side, group, tcp, hand, left_finger, right_finger, finger_joint_prefix;
};

}  // namespace fr3_cooperative_control
