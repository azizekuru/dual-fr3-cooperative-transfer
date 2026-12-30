#pragma once

// Geometric Jacobian of an FR3 arm and the measures derived from it.
//
// The Jacobian J (6 x 7) maps joint velocities to the TCP twist:
//   [v; w] = J(q) * qdot
// Column i belongs to revolute joint i with world axis z_i through point p_i:
//   J_i = [ z_i x (p_tcp - p_i) ; z_i ]
// From the singular values s_1 >= ... >= s_6 of J:
//   manipulability   w = sqrt(det(J J^T)) = s_1 * ... * s_6
//   smallest value   s_6 -> 0 near a singularity (a TCP direction becomes
//                    unreachable and needs very large joint speeds)
//   condition number s_1 / s_6
//
// The functions here only measure. SigmaWatch collects the smallest value
// along the paths of one rehearsed posture so the actors can prefer
// well-conditioned postures (see kDefaultMinSigma).

#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/SVD>
#include <moveit/robot_model/revolute_joint_model.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <rclcpp/duration.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>

namespace prism_test::jacobian {

using Matrix=Eigen::Matrix<double,6,Eigen::Dynamic>;

// Our own geometric Jacobian at the origin of `tcp`, expressed in the world
// (planning) frame. Columns follow the group's active joint order, the same
// order MoveIt uses. `state` must have up-to-date link transforms.
inline Matrix geometric(const moveit::core::RobotState & state,const moveit::core::JointModelGroup * group,
  const moveit::core::LinkModel * tcp)
{
  if(!group || !tcp) throw std::invalid_argument("Jacobian needs a joint group and a TCP link");
  const auto & joints=group->getActiveJointModels();
  const Eigen::Vector3d p_tcp=state.getGlobalLinkTransform(tcp).translation();
  Matrix J(6,static_cast<Eigen::Index>(joints.size()));
  for(size_t i=0;i<joints.size();++i) {
    const auto * revolute=dynamic_cast<const moveit::core::RevoluteJointModel *>(joints[i]);
    if(!revolute) throw std::invalid_argument("Jacobian supports revolute joints only: "+joints[i]->getName());
    // The child link frame sits on the joint; the axis is given in that frame.
    const Eigen::Isometry3d & frame=state.getGlobalLinkTransform(revolute->getChildLinkModel());
    const Eigen::Vector3d z=frame.linear()*revolute->getAxis();
    const Eigen::Vector3d p=frame.translation();
    J.block<3,1>(0,static_cast<Eigen::Index>(i))=z.cross(p_tcp-p);
    J.block<3,1>(3,static_cast<Eigen::Index>(i))=z;
  }
  return J;
}

// MoveIt's Jacobian for the same point, rotated from the group root frame into
// the world frame so it can be compared with geometric().
inline Matrix moveitWorld(const moveit::core::RobotState & state,const moveit::core::JointModelGroup * group,
  const moveit::core::LinkModel * tcp)
{
  Eigen::MatrixXd J;
  if(!state.getJacobian(group,tcp,Eigen::Vector3d::Zero(),J)) throw std::runtime_error("MoveIt Jacobian failed");
  const auto * root=group->getJointModels().front()->getParentLinkModel();
  Eigen::Matrix3d R=Eigen::Matrix3d::Identity();
  if(root) R=state.getGlobalLinkTransform(root).linear();
  Matrix out(6,J.cols());
  out.topRows<3>()=R*J.topRows<3>();
  out.bottomRows<3>()=R*J.bottomRows<3>();
  return out;
}

struct Measures {
  double min_singular=0.,max_singular=0.,manipulability=0.,condition=std::numeric_limits<double>::infinity();
};

inline Measures measures(const Matrix & J) {
  const Eigen::JacobiSVD<Eigen::MatrixXd> svd(J);
  const auto & s=svd.singularValues();
  Measures m;
  m.max_singular=s.maxCoeff();m.min_singular=s.minCoeff();
  m.manipulability=s.prod();
  if(m.min_singular>0.) m.condition=m.max_singular/m.min_singular;
  return m;
}

// Worst values along one trajectory of one arm.
struct TrajectoryReport {
  size_t points=0;
  double min_singular=std::numeric_limits<double>::infinity(),min_singular_time=0.;
  double min_manipulability=std::numeric_limits<double>::infinity();
  double max_condition=0.;
  double max_linear_speed=0.,max_angular_speed=0.;  // TCP, from v = J * qdot
  bool has_velocities=false;
};

// `base` supplies every joint that the trajectory does not name.
inline TrajectoryReport analyse(const moveit::core::RobotState & base,const moveit::core::JointModelGroup * group,
  const moveit::core::LinkModel * tcp,const moveit_msgs::msg::RobotTrajectory & trajectory)
{
  TrajectoryReport r;
  const auto & jt=trajectory.joint_trajectory;
  if(jt.points.empty()) return r;
  const auto & order=group->getActiveJointModelNames();
  // Map trajectory columns to Jacobian columns.
  std::vector<int> column(order.size(),-1);
  for(size_t j=0;j<order.size();++j)
    for(size_t k=0;k<jt.joint_names.size();++k)
      if(jt.joint_names[k]==order[j]) column[j]=static_cast<int>(k);
  if(std::find(column.begin(),column.end(),-1)!=column.end())
    throw std::invalid_argument("Trajectory does not contain every joint of "+group->getName());
  moveit::core::RobotState state(base);
  Eigen::VectorXd qdot(static_cast<Eigen::Index>(order.size()));
  for(const auto & point:jt.points) {
    state.setVariablePositions(jt.joint_names,point.positions);
    state.updateLinkTransforms();
    const Matrix J=geometric(state,group,tcp);
    const Measures m=measures(J);
    ++r.points;
    if(m.min_singular<r.min_singular) {
      r.min_singular=m.min_singular;r.min_singular_time=rclcpp::Duration(point.time_from_start).seconds();
    }
    r.min_manipulability=std::min(r.min_manipulability,m.manipulability);
    r.max_condition=std::max(r.max_condition,m.condition);
    if(point.velocities.size()==jt.joint_names.size()) {
      for(size_t j=0;j<order.size();++j) qdot(static_cast<Eigen::Index>(j))=point.velocities[static_cast<size_t>(column[j])];
      const Eigen::Matrix<double,6,1> twist=J*qdot;
      r.max_linear_speed=std::max(r.max_linear_speed,twist.head<3>().norm());
      r.max_angular_speed=std::max(r.max_angular_speed,twist.tail<3>().norm());
      r.has_velocities=true;
    }
  }
  return r;
}

// One log line per executed trajectory. Never throws: a measurement problem
// must not stop a motion.
inline void logReport(const rclcpp::Logger & logger,const moveit::core::RobotState & current,const std::string & group_name,
  const std::string & tcp_name,const moveit_msgs::msg::RobotTrajectory & trajectory,bool paired)
{
  try {
    const auto * group=current.getJointModelGroup(group_name);
    const auto * tcp=current.getLinkModel(tcp_name);
    const auto r=analyse(current,group,tcp,trajectory);
    if(!r.points) return;
    const double duration=rclcpp::Duration(trajectory.joint_trajectory.points.back().time_from_start).seconds();
    RCLCPP_INFO(logger,"JACOBIAN REPORT: group=%s paired=%d points=%zu duration=%.2f s min_sigma=%.4f at_t=%.2f s "
      "min_manipulability=%.5f max_condition=%.1f max_tcp_linear=%.3f m/s max_tcp_angular=%.3f rad/s%s",
      group_name.c_str(),paired ? 1 : 0,r.points,duration,r.min_singular,r.min_singular_time,r.min_manipulability,
      r.max_condition,r.max_linear_speed,r.max_angular_speed,r.has_velocities ? "" : " (no velocities)");
  } catch(const std::exception & e) {
    RCLCPP_WARN(logger,"JACOBIAN REPORT skipped: %s",e.what());
  }
}

// Postures whose rehearsed paths come closer to a singularity than this are
// only used when no better-conditioned posture qualifies. Normal motions in the
// mixed queue stay above 0.06; the ready posture is 0.22 and a nearly stretched
// elbow 0.05. Parameter "jacobian_min_sigma" overrides it; 0 disables it.
constexpr double kDefaultMinSigma=.05;

// Smallest sigma_min over every state observed since reset(). Fed by the
// actors' checked fine paths; save()/restore() drop a rejected sub-candidate.
class SigmaWatch {
public:
  void reset() {std::lock_guard<std::mutex> lock(mutex_);min_=std::numeric_limits<double>::infinity();}
  double save() const {std::lock_guard<std::mutex> lock(mutex_);return min_;}
  void restore(double value) {std::lock_guard<std::mutex> lock(mutex_);min_=value;}
  double min() const {return save();}
  void observe(const moveit::core::RobotState & state,const std::string & group_name,const std::string & tcp_name) {
    const auto * group=state.getJointModelGroup(group_name);
    const auto * tcp=state.getLinkModel(tcp_name);
    double sigma;
    if(state.dirtyLinkTransforms()) {
      moveit::core::RobotState updated(state);updated.updateLinkTransforms();
      sigma=measures(geometric(updated,group,tcp)).min_singular;
    } else sigma=measures(geometric(state,group,tcp)).min_singular;
    std::lock_guard<std::mutex> lock(mutex_);
    min_=std::min(min_,sigma);
  }
private:
  mutable std::mutex mutex_;
  double min_=std::numeric_limits<double>::infinity();
};

inline double minSigmaParameter(const rclcpp::Node::SharedPtr & node) {
  if(!node->has_parameter("jacobian_min_sigma"))
    node->declare_parameter("jacobian_min_sigma",kDefaultMinSigma);
  return node->get_parameter("jacobian_min_sigma").as_double();
}

}  // namespace prism_test::jacobian
