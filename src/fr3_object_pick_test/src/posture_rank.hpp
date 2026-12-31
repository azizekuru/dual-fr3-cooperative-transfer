#pragma once
// Cheap pre-score for IK posture candidates, shared by both arms.
//
// A full rehearsal of one candidate (entry, lift, exit, carry) costs several
// seconds. Before that, each candidate is scored in milliseconds: sigma_min of
// the TCP Jacobian and the joint-limit margin at a few key poses of the coming
// straight paths, each solved by IK seeded from the previous key pose so it
// stays on the candidate's branch. The ranking only orders the rehearsals; the
// full rehearsal still accepts or rejects every candidate.

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include <Eigen/Geometry>
#include <moveit/robot_state/robot_state.hpp>

#include "fr3_cooperative_control/arm_motion.hpp"
#include "jacobian_metrics.hpp"

namespace prism_test::posture_rank {

struct Ranked {
  moveit::core::RobotState state;
  double sigma=std::numeric_limits<double>::infinity();
  double margin=std::numeric_limits<double>::infinity();  // -1: a key pose was unreachable
  double change=0.;
};

inline Ranked score(const moveit::core::RobotState & candidate,const moveit::core::JointModelGroup * group,
  const std::string & tcp_name,const std::vector<Eigen::Isometry3d> & keys,double change)
{
  Ranked r{candidate};r.change=change;
  const auto * tcp=candidate.getLinkModel(tcp_name);
  const auto measure=[&](const moveit::core::RobotState & s) {
    r.sigma=std::min(r.sigma,jacobian::measures(jacobian::geometric(s,group,tcp)).min_singular);
    r.margin=std::min(r.margin,fr3_cooperative_control::ArmMotion::jointLimitMargin(s,group));
  };
  measure(candidate);
  auto probe=candidate;
  for(const auto & key:keys) {
    if(!probe.setFromIK(group,key,tcp_name,.02)) {r.margin=-1.;break;}
    probe.update();measure(probe);
  }
  return r;
}

// Conditioned postures (sigma >= min_sigma) first, then larger margin, then
// the smallest reconfiguration from the current posture.
inline void sort(std::vector<Ranked> & ranked,double min_sigma) {
  std::stable_sort(ranked.begin(),ranked.end(),[min_sigma](const Ranked & a,const Ranked & b) {
    const bool ga=a.sigma>=min_sigma,gb=b.sigma>=min_sigma;
    if(ga!=gb) return ga;
    if(std::abs(a.margin-b.margin)>.01) return a.margin>b.margin;
    return a.change<b.change;
  });
}

}  // namespace prism_test::posture_rank
