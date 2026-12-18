// A local timing alternative for an already collision-checked straight path.
// Does not change the shared transfer implementation or relax its constraints.
#pragma once
#include <functional>
#include "fr3_cooperative_control/arm_motion.hpp"

namespace prism_test {
using Validate = std::function<void(const moveit::core::RobotState &)>;

inline robot_trajectory::RobotTrajectory checkedTiming(
  const robot_trajectory::RobotTrajectory & raw, const std::string & tcp_name,
  double scale, const Validate & validate)
{
  using fr3_cooperative_control::require;
  const auto * group=raw.getGroup();
  require(group && raw.getWayPointCount()>=2 && std::isfinite(scale) && scale>0 && scale<=1,
    "Invalid prism fallback path/scale");
  auto waypoint=raw.getFirstWayPoint();waypoint.update();
  const Eigen::Isometry3d start=waypoint.getGlobalLinkTransform(tcp_name);
  auto last_state=raw.getLastWayPoint();last_state.update();
  const Eigen::Isometry3d end=last_state.getGlobalLinkTransform(tcp_name);
  const Eigen::Vector3d direction=end.translation()-start.translation();
  require(direction.squaredNorm()>1e-16,"Prism fallback needs a nonzero straight path");
  const Eigen::Quaterniond start_q(start.rotation()),end_q(end.rotation());
  const auto & names=group->getVariableNames();
  const auto zeroDerivatives=[&names](moveit::core::RobotState & state) {
    for(const auto & name:names) {state.setVariableVelocity(name,0);state.setVariableAcceleration(name,0);}
  };
  validate(waypoint);zeroDerivatives(waypoint);
  robot_trajectory::RobotTrajectory timed(raw.getRobotModel(),group);
  timed.addSuffixWayPoint(waypoint,0);
  const size_t last=raw.getWayPointCount()-1;
  for(size_t from=0;from<last;) {
    size_t to=std::min(from+20,last);double duration=0;
    for(;;) {
      const auto & a=raw.getWayPoint(from);const auto & b=raw.getWayPoint(to);
      duration=.02;double delta_max=0;
      for(const auto & name:names) {
        const auto & limits=raw.getRobotModel()->getVariableBounds(name);
        const double v=std::min(-limits.min_velocity_,limits.max_velocity_)*scale;
        const double acc=std::min(-limits.min_acceleration_,limits.max_acceleration_)*scale;
        require(limits.velocity_bounded_ && limits.acceleration_bounded_ &&
          std::isfinite(v) && std::isfinite(acc) && v>0 && acc>0,"Missing prism fallback limits");
        const double delta=std::abs(b.getVariablePosition(name)-a.getVariablePosition(name));
        require(std::isfinite(delta),"Nonfinite prism joint position");delta_max=std::max(delta_max,delta);
        // Zero endpoint velocity/acceleration => monotonic quintic controller spline.
        // Its peak derivatives are 1.875*dq/T and (10/sqrt(3))*dq/T^2.
        duration=std::max({duration,1.875*delta/v,std::sqrt(5.773502691896258*delta/acc)});
      }
      bool valid=delta_max<.02;
      const int samples=std::max(2,static_cast<int>(std::ceil(delta_max/.001)));
      for(int sample=0;sample<=samples && valid;++sample) {
        a.interpolate(b,static_cast<double>(sample)/samples,waypoint);waypoint.update();
        const auto & tf=waypoint.getGlobalLinkTransform(tcp_name);
        const double ratio=std::clamp((tf.translation()-start.translation()).dot(direction)/direction.squaredNorm(),0.,1.);
        valid=(tf.translation()-(start.translation()+ratio*direction)).norm()<.00005 &&
          Eigen::Quaterniond(tf.rotation()).angularDistance(start_q.slerp(ratio,end_q))<.0015;
        if(valid) {
          try {validate(waypoint);} catch(const std::runtime_error &) {valid=false;}
        }
      }
      if(valid) break;
      require(to>from+1,"Prism fallback failed Cartesian/collision/joint validation");
      to=from+(to-from)/2;
    }
    waypoint=raw.getWayPoint(to);waypoint.update();zeroDerivatives(waypoint);
    timed.addSuffixWayPoint(waypoint,1.05*duration);from=to;
  }
  require(std::isfinite(timed.getDuration()) && timed.getDuration()>0,"Invalid prism fallback duration");
  return timed;
}
}  // namespace prism_test
