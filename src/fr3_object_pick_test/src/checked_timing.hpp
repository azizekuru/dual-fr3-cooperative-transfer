// A local timing alternative for an already collision-checked straight path.
// Does not change the shared transfer implementation or relax its constraints.
#pragma once
#include <array>
#include <functional>
#include <cstdlib>
#include <string_view>
#include "fr3_cooperative_control/arm_motion.hpp"
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.hpp>
#include "motion_constants.hpp"

namespace prism_test {
using Validate = std::function<void(const moveit::core::RobotState &)>;

// Gazebo diagnostic: exercise recovery on empty grasp approaches, including independent ones.
inline bool exerciseEntryRecovery() {
  const auto value=std::getenv("FR3_TEST_ENTRY_RECOVERY");
  return value && std::string_view(value)=="1";
}

inline bool recoverEntryTiming(fr3_cooperative_control::ArmMotion & motion,
  const robot_trajectory::RobotTrajectory & raw, robot_trajectory::RobotTrajectory & result,
  double scale,const Validate & validate,const rclcpp::Logger & logger)
{
  using fr3_cooperative_control::require;
  if(raw.getWayPointCount()<9) return false;
  const auto & tcp=motion.tcp();
  const auto start=raw.getFirstWayPoint().getGlobalLinkTransform(tcp);
  const auto end=raw.getLastWayPoint().getGlobalLinkTransform(tcp);
  const Eigen::Vector3d delta=end.translation()-start.translation();
  const Eigen::Quaterniond q(start.rotation()),goal(end.rotation());
  if(delta.squaredNorm()<1e-12 || q.angularDistance(goal)>.0015) return false;
  const auto & names=raw.getGroup()->getVariableNames();
  const auto last=raw.getWayPointCount()-1;
  for(size_t stride:{8u,4u,2u}) {
    robot_trajectory::RobotTrajectory trial(raw.getRobotModel(),raw.getGroup());
    for(size_t i=0;i<last;i+=stride) trial.addSuffixWayPoint(raw.getWayPoint(i),0.);
    trial.addSuffixWayPoint(raw.getLastWayPoint(),0.);
    if(!motion.timeWithRetry(trial,scale,true)) continue;
    try {
      require(trial.getWayPointCount()>=2 && std::isfinite(trial.getDuration()) &&
              trial.getDuration()>0.,"Invalid entry duration");
      auto sample=trial.getFirstWayPoint();
      double previous=0.;
      for(size_t i=0;i<trial.getWayPointCount();++i) {
        const auto & b=trial.getWayPoint(i);
        const auto & a=i ? trial.getWayPoint(i-1) : b;
        double change=0.;
        for(const auto & name:names) {
          const double d=std::abs(b.getVariablePosition(name)-a.getVariablePosition(name));
          require(d<.02,"Entry joint jump");
          change=std::max(change,d);
        }
        const int steps=std::max(1,int(std::ceil(change/.001)));
        for(int j=1;j<=steps;++j) {
          a.interpolate(b,double(j)/steps,sample);sample.update();
          const auto & tf=sample.getGlobalLinkTransform(tcp);
          const double ratio=std::clamp((tf.translation()-start.translation()).dot(delta)/delta.squaredNorm(),0.,1.);
          require(ratio>=previous-1e-5 &&
                  (tf.translation()-start.translation()-ratio*delta).norm()<.00005 &&
                  Eigen::Quaterniond(tf.rotation()).angularDistance(q.slerp(ratio,goal))<.0015,
                  "Entry left checked corridor");
          previous=ratio;
          validate(sample);
        }
      }
      require((trial.getFirstWayPoint().getGlobalLinkTransform(tcp).translation()-start.translation()).norm()<.00005 &&
              (trial.getLastWayPoint().getGlobalLinkTransform(tcp).translation()-end.translation()).norm()<.00005,
              "Entry endpoint changed");
      result=std::move(trial);
      RCLCPP_INFO(logger,"ENTRY TIMING RECOVERED: stride=%zu duration=%.3f sim s",stride,result.getDuration());
      return true;
    } catch(const std::runtime_error & e) {
      RCLCPP_WARN(logger,"ENTRY TIMING REJECTED: %s",e.what());
    }
  }
  return false;
}

// Two-phase timing for an already collision-checked straight grasp entry.
// The geometry stays the checked fine path; only the timing changes. The part
// farther than slow_distance from the grasp is timed at fast_scale. The final
// part, where the open fingers straddle the object, keeps the normal entry
// velocity scale and uses fast_scale only for acceleration, so it reaches and
// leaves that speed sooner. Its peak TCP speed is held at or below the peak of
// the single-speed entry: if faster ramps would exceed it (curved joint path),
// the slow phase is retimed proportionally slower. Both phases start and end
// at rest. On any failed check the result is left untouched and false is
// returned, so the caller keeps the single-speed timing.
// TimeTrajectory(trajectory, velocity_scale, acceleration_scale).
using TimeTrajectory = std::function<bool(robot_trajectory::RobotTrajectory &,double,double)>;
inline double peakTcpSpeed(const robot_trajectory::RobotTrajectory & t,const std::string & tcp) {
  double peak=0.;
  for(size_t i=1;i<t.getWayPointCount();++i) {
    const double dt=t.getWayPointDurationFromPrevious(i);
    if(dt>0.) peak=std::max(peak,(t.getWayPoint(i).getGlobalLinkTransform(tcp).translation()-
      t.getWayPoint(i-1).getGlobalLinkTransform(tcp).translation()).norm()/dt);
  }
  return peak;
}
inline bool twoSpeedEntryTiming(const std::string & tcp,const TimeTrajectory & time,
  const robot_trajectory::RobotTrajectory & raw, robot_trajectory::RobotTrajectory & result,
  double fast_scale,double slow_scale,double slow_distance,const Validate & validate,
  const rclcpp::Logger & logger)
{
  using fr3_cooperative_control::require;
  if(raw.getWayPointCount()<9 || !(fast_scale>slow_scale) || !(slow_distance>0.)) return false;
  const auto start=raw.getFirstWayPoint().getGlobalLinkTransform(tcp);
  const auto end=raw.getLastWayPoint().getGlobalLinkTransform(tcp);
  const Eigen::Vector3d delta=end.translation()-start.translation();
  const Eigen::Quaterniond q(start.rotation()),goal(end.rotation());
  if(delta.norm()<slow_distance+.01) return false;
  const size_t last=raw.getWayPointCount()-1;
  size_t split=last;
  for(size_t i=0;i<=last;++i)
    if((raw.getWayPoint(i).getGlobalLinkTransform(tcp).translation()-end.translation()).norm()<=slow_distance) {
      split=i;break;
    }
  if(split<4 || split+4>last) return false;
  const auto timed=[&](size_t from,size_t to,double velocity,double acceleration,robot_trajectory::RobotTrajectory & out) {
    out.clear();
    for(size_t i=from;i<=to;++i) out.addSuffixWayPoint(raw.getWayPoint(i),0.);
    return time(out,velocity,acceleration);
  };
  robot_trajectory::RobotTrajectory reference(raw.getRobotModel(),raw.getGroup());
  robot_trajectory::RobotTrajectory outer(raw.getRobotModel(),raw.getGroup());
  robot_trajectory::RobotTrajectory inner(raw.getRobotModel(),raw.getGroup());
  if(!timed(0,last,slow_scale,slow_scale,reference) || !timed(0,split,fast_scale,fast_scale,outer) ||
     !timed(split,last,slow_scale,fast_scale,inner)) {
    RCLCPP_WARN(logger,"TWO SPEED ENTRY REJECTED: phase timing failed; keeping single-speed entry");
    return false;
  }
  const double limit=peakTcpSpeed(reference,tcp);
  double slow_velocity=slow_scale;
  for(int retry=0;retry<3 && peakTcpSpeed(inner,tcp)>limit;++retry) {
    slow_velocity*=.99*limit/peakTcpSpeed(inner,tcp);
    if(!timed(split,last,slow_velocity,fast_scale,inner)) {
      RCLCPP_WARN(logger,"TWO SPEED ENTRY REJECTED: slow phase retiming failed; keeping single-speed entry");
      return false;
    }
  }
  try {
    require(limit>0. && peakTcpSpeed(inner,tcp)<=limit*1.001,"Slow phase faster than single-speed entry");
    const auto & names=raw.getGroup()->getVariableNames();
    const auto & junction=outer.getLastWayPoint();
    for(const auto & name:names)
      require(std::abs(junction.getVariablePosition(name)-inner.getFirstWayPoint().getVariablePosition(name))<1e-6 &&
              std::abs(junction.getVariableVelocity(name))<1e-6,"Phase junction is not a common rest state");
    robot_trajectory::RobotTrajectory joined(outer,true);
    for(size_t i=1;i<inner.getWayPointCount();++i)
      joined.addSuffixWayPoint(inner.getWayPoint(i),inner.getWayPointDurationFromPrevious(i));
    require(joined.getWayPointCount()>=2 && std::isfinite(joined.getDuration()) && joined.getDuration()>0.,
            "Invalid two-speed entry duration");
    auto sample=joined.getFirstWayPoint();
    double previous=0.;
    for(size_t i=0;i<joined.getWayPointCount();++i) {
      const auto & b=joined.getWayPoint(i);
      const auto & a=i ? joined.getWayPoint(i-1) : b;
      double change=0.;
      for(const auto & name:names) {
        const double d=std::abs(b.getVariablePosition(name)-a.getVariablePosition(name));
        require(d<.02,"Two-speed entry joint jump");
        change=std::max(change,d);
      }
      const int steps=std::max(1,int(std::ceil(change/.001)));
      for(int j=1;j<=steps;++j) {
        a.interpolate(b,double(j)/steps,sample);sample.update();
        const auto & tf=sample.getGlobalLinkTransform(tcp);
        const double ratio=std::clamp((tf.translation()-start.translation()).dot(delta)/delta.squaredNorm(),0.,1.);
        require(ratio>=previous-1e-5 &&
                (tf.translation()-start.translation()-ratio*delta).norm()<.0001 &&
                Eigen::Quaterniond(tf.rotation()).angularDistance(q.slerp(ratio,goal))<.0015,
                "Two-speed entry left checked corridor");
        previous=ratio;
        validate(sample);
      }
    }
    require((joined.getLastWayPoint().getGlobalLinkTransform(tcp).translation()-end.translation()).norm()<.00005,
            "Two-speed entry endpoint changed");
    const double fast_m=(raw.getWayPoint(split).getGlobalLinkTransform(tcp).translation()-start.translation()).norm();
    RCLCPP_INFO(logger,"TWO SPEED ENTRY: fast scale=%.3f over %.3f m (%.3f s), slow velocity scale=%.4f over %.3f m (%.3f s), "
      "total=%.3f sim s (single-speed %.3f s); slow-zone peak TCP %.4f <= single-speed peak %.4f m/s",
      fast_scale,fast_m,outer.getDuration(),slow_velocity,delta.norm()-fast_m,inner.getDuration(),
      joined.getDuration(),reference.getDuration(),peakTcpSpeed(inner,tcp),limit);
    result=std::move(joined);
    return true;
  } catch(const std::runtime_error & e) {
    RCLCPP_WARN(logger,"TWO SPEED ENTRY REJECTED: %s; keeping single-speed entry",e.what());
  }
  return false;
}

inline bool twoSpeedEntryTiming(fr3_cooperative_control::ArmMotion & motion,
  const robot_trajectory::RobotTrajectory & raw, robot_trajectory::RobotTrajectory & result,
  double fast_scale,double slow_scale,double slow_distance,const Validate & validate,
  const rclcpp::Logger & logger)
{
  // Same TOTG variants as ArmMotion::timeWithRetry(fine=true), with separate
  // velocity and acceleration scales.
  const auto time=[](robot_trajectory::RobotTrajectory & t,double velocity,double acceleration) {
    const robot_trajectory::RobotTrajectory original(t,true);
    for(const auto & v:{std::array<double,3>{.00001,.005,.000001},std::array<double,3>{.00002,.005,.00001},
                        std::array<double,3>{.000005,.0025,.000001}}) {
      t=robot_trajectory::RobotTrajectory(original,true);
      trajectory_processing::TimeOptimalTrajectoryGeneration timing(v[0],v[1],v[2]);
      if(timing.computeTimeStamps(t,fr3_cooperative_control::speed(velocity),fr3_cooperative_control::speed(acceleration)))
        return true;
    }
    t=robot_trajectory::RobotTrajectory(original,true);
    return false;
  };
  return twoSpeedEntryTiming(motion.tcp(),time,raw,result,fast_scale,slow_scale,slow_distance,validate,logger);
}

// Intermediate timing fallback for an already collision-checked straight path.
// The geometry is unchanged; TOTG is run again at lower fractions of the
// requested scale (limits::kTimingStepDown) and every result must pass
// `check`, which throws std::runtime_error on any invalid timed state. Tried
// before checkedTiming(), whose stop-and-go segments are much slower.
using CheckTimed = std::function<void(robot_trajectory::RobotTrajectory &)>;
inline bool stepDownTiming(fr3_cooperative_control::ArmMotion & motion,
  const robot_trajectory::RobotTrajectory & raw, robot_trajectory::RobotTrajectory & result,
  double scale, const CheckTimed & check, const rclcpp::Logger & logger, const char * label)
{
  for(const double fraction:limits::kTimingStepDown) {
    robot_trajectory::RobotTrajectory trial(raw,true);
    if(!motion.timeWithRetry(trial,scale*fraction,true)) continue;
    try {check(trial);}
    catch(const std::runtime_error & e) {
      RCLCPP_INFO(logger,"TIMING STEP DOWN: %s x%.2f rejected: %s",label,fraction,e.what());
      continue;
    }
    RCLCPP_INFO(logger,"TIMING STEP DOWN: %s scale %.3f -> %.3f, %.3f sim s",label,scale,scale*fraction,trial.getDuration());
    result=std::move(trial);
    return true;
  }
  return false;
}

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
