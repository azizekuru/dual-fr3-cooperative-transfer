#pragma once

// Object-limited timing of an object-in-hand path.
//
// Today every held path is timed with one small joint scale (0.03 for velocity
// and acceleration alike). The object then moves far below the carry limits
// (offline analysis, test/held_motion_analysis.cpp: about 0.04 m/s^2 linear and
// 0.09 rad/s^2 angular), and most of the time goes into accelerating and
// braking. Here the joint velocity and acceleration scales are chosen so that
// the object itself stays within
//   speed:        v <= 0.10 m/s, w <= 0.30 rad/s   (CarryLimits)
//   acceleration: a <= limit, alpha <= limit         (parameters)
// The object motion follows from the Jacobian of the object centre:
//   v = J qd,  a = change of v over a 25 ms window
// (TOTG's pointwise accelerations jump at switching points; a 5 ms sample
// would show spikes that do not move the object).
//
// Search: time with the original scale, then scale velocity and acceleration
// in proportion to the remaining headroom and re-check; shrink while any limit
// is exceeded. A few TOTG runs per path. The path itself is never changed; the
// caller keeps checking the timed points against the Cartesian corridor and
// the planning scene exactly as before.

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

#include <Eigen/Dense>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.hpp>

#include "jacobian_metrics.hpp"

namespace prism_test::object_timing {

struct Limits {double v=.10,w=.30,a=.10,alpha=.30;};
struct Peaks {double v=0,w=0,a=0,alpha=0,duration=0;bool ok=false;};

// `box`: object centre in the TCP frame.
inline Peaks measure(const robot_trajectory::RobotTrajectory & t,const moveit::core::JointModelGroup * g,
                     const moveit::core::LinkModel * tcp,const Eigen::Vector3d & box) {
  Peaks p;p.ok=t.getWayPointCount()>1;p.duration=t.getDuration();
  const auto n=static_cast<Eigen::Index>(g->getVariableCount());
  std::vector<double> time;std::vector<Eigen::Matrix<double,6,1>> twist;
  double clock=0;
  for(size_t i=0;i<t.getWayPointCount();++i) {
    clock+=t.getWayPointDurationFromPrevious(i);
    moveit::core::RobotState s(t.getWayPoint(i));s.update();
    std::vector<double> qd;s.copyJointGroupVelocities(g,qd);
    Eigen::MatrixXd J=jacobian::geometric(s,g,tcp);
    const Eigen::Vector3d r=s.getGlobalLinkTransform(tcp).linear()*box;   // TCP -> object centre
    for(Eigen::Index c=0;c<J.cols();++c) J.block<3,1>(0,c)+=J.block<3,1>(3,c).cross(r);
    const Eigen::Matrix<double,6,1> v=J*Eigen::Map<Eigen::VectorXd>(qd.data(),n);
    time.push_back(clock);twist.push_back(v);
    p.v=std::max(p.v,v.head<3>().norm());p.w=std::max(p.w,v.tail<3>().norm());
  }
  for(size_t i=0,lo=0,hi=0;i<time.size();++i) {
    while(time[i]-time[lo]>.0125) ++lo;
    while(hi+1<time.size() && time[hi+1]-time[i]<=.0125) ++hi;
    const double dt=time[hi]-time[lo];
    if(dt<.02) continue;   // incomplete window at the ends
    const Eigen::Matrix<double,6,1> a=(twist[hi]-twist[lo])/dt;
    p.a=std::max(p.a,a.head<3>().norm());p.alpha=std::max(p.alpha,a.tail<3>().norm());
  }
  return p;
}

// TOTG with the fine variants of ArmMotion::timeWithRetry, separate scales.
inline bool time(robot_trajectory::RobotTrajectory & t,double velocity,double acceleration) {
  const robot_trajectory::RobotTrajectory original(t,true);
  const std::array<std::array<double,3>,3> variants{{{1e-5,.005,1e-6},{2e-5,.005,1e-5},{5e-6,.0025,1e-6}}};
  for(const auto & v:variants) {
    t=robot_trajectory::RobotTrajectory(original,true);
    trajectory_processing::TimeOptimalTrajectoryGeneration totg(v[0],v[1],v[2]);
    if(totg.computeTimeStamps(t,std::min(1.,velocity),std::min(1.,acceleration))) return true;
  }
  t=robot_trajectory::RobotTrajectory(original,true);
  return false;
}

inline bool within(const Peaks & p,const Limits & l) {
  return p.ok && p.v<=l.v && p.w<=l.w && p.a<=l.a && p.alpha<=l.alpha;
}

struct Result {
  bool ok=false;                     // `timed` holds a faster trajectory within the limits
  double velocity_scale=0,acceleration_scale=0;
  Peaks before,after;
};

// `untimed`: the path's waypoints (any existing timing is replaced).
// `base_scale`: today's joint scale; the result is never slower than it.
inline Result retime(const robot_trajectory::RobotTrajectory & untimed,double base_scale,const Limits & limits,
                     const moveit::core::JointModelGroup * g,const moveit::core::LinkModel * tcp,const Eigen::Vector3d & box,
                     robot_trajectory::RobotTrajectory & timed) {
  Result r;
  robot_trajectory::RobotTrajectory base(untimed,true);
  if(!time(base,base_scale,base_scale)) return r;
  r.before=measure(base,g,tcp,box);
  if(!within(r.before,limits)) return r;   // already at a limit: keep today's timing
  const auto headroom=[&](const Peaks & p,bool speed) {
    const auto ratio=[](double limit,double value){return value>1e-9 ? limit/value : 1e9;};
    return speed ? std::min(ratio(limits.v,p.v),ratio(limits.w,p.w)) : std::min(ratio(limits.a,p.a),ratio(limits.alpha,p.alpha));
  };
  double vs=std::min(1.,base_scale*headroom(r.before,true)),as=std::min(1.,base_scale*headroom(r.before,false));
  for(int attempt=0;attempt<6;++attempt) {
    vs=std::max(vs,base_scale);as=std::max(as,base_scale);
    robot_trajectory::RobotTrajectory candidate(untimed,true);
    if(!time(candidate,vs,as)) break;
    const auto p=measure(candidate,g,tcp,box);
    if(within(p,limits)) {
      if(p.duration<r.before.duration) {
        timed=std::move(candidate);r.ok=true;r.velocity_scale=vs;r.acceleration_scale=as;r.after=p;
      }
      return r;
    }
    // Shrink in proportion to the worst overshoot, with a small safety factor.
    vs*=std::min(1.,.97*headroom(p,true));as*=std::min(1.,.97*headroom(p,false));
    if(vs<=base_scale && as<=base_scale) break;
  }
  return r;
}

}  // namespace prism_test::object_timing
