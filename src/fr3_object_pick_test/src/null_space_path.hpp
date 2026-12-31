#pragma once

// Straight fine path with null-space redundancy resolution, used only as a
// fallback when ArmMotion::checkedFinePath stops.
//
// The FR3 has 7 joints but holding the TCP on a line with a fixed orientation
// needs only 6. checkedFinePath (MoveIt Cartesian interpolation) takes at every
// step the IK solution nearest to the previous one, so the spare degree of
// freedom drifts and a joint (mostly joint6) can walk into its 0.05 rad margin.
//
// Here every 0.1 mm step (0.1 mrad for turns) is
//   dq = J+ e + (I - J+ J) z
// J+ e follows the line exactly; (I - J+ J) z moves only the elbow "inside" the
// arm and does not move the TCP. z pushes a joint away from its limit, and only
// while that joint is closer than 0.25 rad to it; otherwise dq is the plain
// minimum-norm step. A Newton correction then puts the TCP back onto the exact
// line point (1e-6 m / 1e-5 rad).
//
// Every point gets the same checks as checkedFinePath: joint bounds, the joint
// margin (joint5 excluded, ArmMotion::jointLimitMargin), collision against the
// given planning scene (attached object included) and the 0.02 rad jump limit.
// The caller validates and times the points exactly as before.
//
// Offline comparison: test/fine_path_benchmark.cpp.

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <fr3_cooperative_control/arm_motion.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_state/robot_state.hpp>

#include "jacobian_metrics.hpp"

namespace prism_test::null_space {

constexpr double kStep=.0001;        // m per step, as checkedFinePath's MaxEEFStep
constexpr double kTurnStep=.0001;    // rad per step for orientation changes
constexpr double kActivation=.25;    // rad: the push starts this close to a limit
constexpr double kNullStep=.001;     // rad of null-space motion per step while active
constexpr double kJump=.02;          // rad, as checkedFinePath

struct Result {
  bool ok=false;
  std::string reason;                // why it stopped (empty on success)
  double min_margin=std::numeric_limits<double>::infinity();
  double done=0.;                    // completed fraction of the line
  int pushed_steps=0;                // steps on which the null-space push was active
};

inline Eigen::Matrix<double,6,1> poseError(const Eigen::Isometry3d & goal,const Eigen::Isometry3d & now) {
  const Eigen::AngleAxisd turn(goal.linear()*now.linear().transpose());
  Eigen::Matrix<double,6,1> e;e<<goal.translation()-now.translation(),turn.angle()*turn.axis();
  return e;
}

inline Eigen::MatrixXd dampedPinv(const Eigen::MatrixXd & J) {
  const double lambda=1e-4;  // tiny damping, only to stay finite at singularities
  return J.transpose()*(J*J.transpose()+lambda*lambda*Eigen::MatrixXd::Identity(J.rows(),J.rows())).inverse();
}

// Gradient of H = sum over joints closer than kActivation to a limit of
// (1/m - 1/kActivation)^2, m being the distance to that limit. Zero when every
// joint is clear.
inline Eigen::VectorXd limitGradient(const moveit::core::RobotState & s,const moveit::core::JointModelGroup * g) {
  const auto & names=g->getVariableNames();
  Eigen::VectorXd grad=Eigen::VectorXd::Zero(static_cast<Eigen::Index>(names.size()));
  for(size_t i=0;i<names.size();++i) {
    const auto & b=s.getRobotModel()->getVariableBounds(names[i]);
    const double q=s.getVariablePosition(names[i]);
    const double to_hi=b.max_position_-q,to_lo=q-b.min_position_;
    const double m=std::min(to_hi,to_lo);
    if(m>=kActivation) continue;
    const double dH_dm=-2.*(1./std::max(m,1e-6)-1./kActivation)/std::pow(std::max(m,1e-6),2);  // < 0
    grad(static_cast<Eigen::Index>(i))=to_hi<to_lo ? -dH_dm : dH_dm;  // dm/dq = -1 near hi, +1 near lo
  }
  return grad;
}

// The checks of ArmMotion::collisionCheck. Returns an empty string if valid.
inline std::string check(const planning_scene::PlanningScene & scene,moveit::core::RobotState & s,
  const moveit::core::JointModelGroup * g,double min_margin,double & margin)
{
  s.update();
  if(!s.satisfiesBounds(g)) return "outside joint bounds";
  margin=fr3_cooperative_control::ArmMotion::jointLimitMargin(s,g);
  if(min_margin>=0 && margin<min_margin) {
    std::string joint;double closest=std::numeric_limits<double>::infinity();
    for(const auto & name:g->getVariableNames()) {
      if(name.size()>=7 && name.compare(name.size()-7,7,"_joint5")==0) continue;
      const auto & b=s.getRobotModel()->getVariableBounds(name);
      const double q=s.getVariablePosition(name),d=std::min(q-b.min_position_,b.max_position_-q);
      if(d<closest) {closest=d;joint=name;}
    }
    return "joint margin "+std::to_string(margin)+" rad ("+joint+")";
  }
  if(scene.isStateColliding(s,g->getName())) return "collision";
  return "";
}

// Fills `path` with the start state and one state per step (the layout of
// computeCartesianPath). On failure `path` is cleared.
inline Result finePath(const planning_scene::PlanningScene & scene,moveit::core::RobotState state,
  const moveit::core::JointModelGroup * g,const moveit::core::LinkModel * tcp,
  const Eigen::Isometry3d & target,double min_margin,std::vector<moveit::core::RobotStatePtr> & path)
{
  Result result;path.clear();
  const auto fail=[&](const std::string & why) {result.reason=why;path.clear();return result;};
  double margin=0.;
  if(const auto why=check(scene,state,g,min_margin,margin);!why.empty()) return fail("start state: "+why);
  result.min_margin=margin;
  path.push_back(std::make_shared<moveit::core::RobotState>(state));
  const Eigen::Isometry3d start=state.getGlobalLinkTransform(tcp);
  const Eigen::Quaterniond q0(start.linear()),q1(target.linear());
  const double length=(target.translation()-start.translation()).norm();
  const double angle=q0.angularDistance(q1);
  const int steps=std::max(1,static_cast<int>(std::ceil(std::max(length/kStep,angle/kTurnStep))));
  const auto n=static_cast<Eigen::Index>(g->getVariableCount());
  std::vector<double> q,before;
  for(int k=1;k<=steps;++k) {
    const double s=double(k)/steps;
    Eigen::Isometry3d goal=Eigen::Isometry3d::Identity();
    goal.translation()=start.translation()+s*(target.translation()-start.translation());
    goal.linear()=q0.slerp(s,q1).toRotationMatrix();
    state.copyJointGroupPositions(g,before);q=before;
    Eigen::Map<Eigen::VectorXd> qv(q.data(),n);
    // 1. Line step plus the bounded null-space push.
    const Eigen::MatrixXd J=jacobian::geometric(state,g,tcp);
    const Eigen::MatrixXd Jp=dampedPinv(J);
    Eigen::VectorXd push=-(Eigen::MatrixXd::Identity(n,n)-Jp*J)*limitGradient(state,g);
    if(push.norm()>1e-12) {push*=kNullStep/push.norm();++result.pushed_steps;}
    qv+=Jp*poseError(goal,state.getGlobalLinkTransform(tcp))+push;
    state.setJointGroupPositions(g,q);state.update();
    // 2. Newton correction back onto the exact line point.
    for(int it=0;it<20;++it) {
      const auto e=poseError(goal,state.getGlobalLinkTransform(tcp));
      if(e.head<3>().norm()<1e-6 && e.tail<3>().norm()<1e-5) break;
      state.copyJointGroupPositions(g,q);
      qv+=dampedPinv(jacobian::geometric(state,g,tcp))*e;
      state.setJointGroupPositions(g,q);state.update();
    }
    const auto e=poseError(goal,state.getGlobalLinkTransform(tcp));
    // Same corridor as checkedFinePath's CartesianPrecision{1e-5, 1e-4}.
    if(e.head<3>().norm()>1e-5 || e.tail<3>().norm()>1e-4) return fail("no convergence");
    if(const auto why=check(scene,state,g,min_margin,margin);!why.empty()) return fail(why);
    state.copyJointGroupPositions(g,q);
    for(size_t j=0;j<q.size();++j)
      if(std::abs(q[j]-before[j])>=kJump) return fail("joint jump on "+g->getVariableNames()[j]);
    result.min_margin=std::min(result.min_margin,margin);result.done=s;
    path.push_back(std::make_shared<moveit::core::RobotState>(state));
  }
  result.ok=true;
  return result;
}

}  // namespace prism_test::null_space
