// Offline check of the two-speed grasp entry timing on the real FR3 duo model.
// For both arms a 12 cm straight entry along the tool axis is built from the
// ready posture. The check requires that:
//  1. the two-speed timing is accepted and is shorter than the single-speed one;
//  2. the TCP speed in the final slow zone never exceeds the peak speed of the
//     single-speed entry (the same velocity scale, only faster ramps);
//  3. the path end and the tool orientation are unchanged;
//  4. an impossible split (slow zone longer than the path) is refused and
//     leaves the result untouched;
//  5. a rehearsal scope nests, restores and never leaks into another thread.
// Needs robot_description and robot_description_semantic parameters.
#include <cstdio>
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.hpp>
#include <rclcpp/rclcpp.hpp>
#include <thread>
#include "../src/checked_timing.hpp"
#include "../src/free_motion.hpp"
#include "../src/jacobian_metrics.hpp"
namespace jac=prism_test::jacobian;
namespace {
void check(bool ok,const std::string & what) {if(!ok) throw std::runtime_error(what);}

// Same TOTG settings as ArmMotion::timeWithRetry(fine=true), first variant.
bool totg(robot_trajectory::RobotTrajectory & t,double velocity,double acceleration) {
  trajectory_processing::TimeOptimalTrajectoryGeneration timing(.00001,.005,.000001);
  return timing.computeTimeStamps(t,velocity,acceleration);
}

// Peak TCP speed (m/s) while the TCP is within distance of the end point.
double peakSpeedNearEnd(const robot_trajectory::RobotTrajectory & t,const moveit::core::LinkModel * tcp,double distance) {
  const Eigen::Vector3d end=t.getLastWayPoint().getGlobalLinkTransform(tcp).translation();
  double peak=0.;
  for(size_t i=1;i<t.getWayPointCount();++i) {
    const Eigen::Vector3d a=t.getWayPoint(i-1).getGlobalLinkTransform(tcp).translation();
    const Eigen::Vector3d b=t.getWayPoint(i).getGlobalLinkTransform(tcp).translation();
    const double dt=t.getWayPointDurationFromPrevious(i);
    if(dt>0. && (a-end).norm()<=distance) peak=std::max(peak,(b-a).norm()/dt);
  }
  return peak;
}
}  // namespace

int main(int argc,char **argv) {
  rclcpp::init(argc,argv);int code=0;
  auto node=std::make_shared<rclcpp::Node>("prism_two_speed_entry_check",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  try {
    robot_model_loader::RobotModelLoader loader(node);auto model=loader.getModel();
    check(bool(model),"Robot model missing");
    const std::vector<double> ready{0,-.785,0,-2.356,0,1.571,.785};
    for(const std::string side:{"left","right"}) {
      const std::string group_name=side=="left" ? "arm_1" : "arm_2";
      const std::string tcp_name=side+"_fr3v2_hand_tcp";
      const auto * group=model->getJointModelGroup(group_name);
      const auto * tcp=model->getLinkModel(tcp_name);
      check(group && tcp,"Unexpected "+group_name+" model");
      moveit::core::RobotState state(model);state.setToDefaultValues();
      state.setJointGroupPositions(group,ready);state.update();
      const Eigen::Isometry3d start=state.getGlobalLinkTransform(tcp);
      const Eigen::Vector3d direction=start.linear().col(2);
      // Straight 12 cm entry along the tool axis, 0.5 mm steps, constant
      // orientation; each point solved by Jacobian Newton steps.
      robot_trajectory::RobotTrajectory raw(model,group);
      raw.addSuffixWayPoint(state,0.);
      for(int k=1;k<=240;++k) {
        const Eigen::Vector3d goal=start.translation()+direction*(.0005*k);
        for(int it=0;it<50;++it) {
          const Eigen::Isometry3d now=state.getGlobalLinkTransform(tcp);
          const Eigen::AngleAxisd turn(start.linear()*now.linear().transpose());
          Eigen::Matrix<double,6,1> error;error<<goal-now.translation(),turn.angle()*turn.axis();
          if(error.norm()<1e-9) break;
          const Eigen::VectorXd dq=jac::geometric(state,group,tcp).completeOrthogonalDecomposition().solve(error);
          std::vector<double> q;state.copyJointGroupPositions(group,q);
          for(int j=0;j<7;++j) q[static_cast<size_t>(j)]+=dq(j);
          state.setJointGroupPositions(group,q);state.update();
        }
        check((state.getGlobalLinkTransform(tcp).translation()-goal).norm()<1e-7,group_name+": straight path IK failed");
        raw.addSuffixWayPoint(state,0.);
      }
      int validated=0;
      const prism_test::Validate validate=[&](const moveit::core::RobotState & s) {
        check(s.satisfiesBounds(group),"Sample outside joint bounds");++validated;
      };
      const double slow=.03,fast=.10,zone=.04;

      robot_trajectory::RobotTrajectory single(raw,true);
      check(totg(single,slow,slow),group_name+": single-speed TOTG failed");

      robot_trajectory::RobotTrajectory two(raw,true);
      const bool accepted=prism_test::twoSpeedEntryTiming(tcp_name,totg,raw,two,fast,slow,zone,validate,node->get_logger());
      check(accepted,group_name+": two-speed timing refused");
      check(validated>0,group_name+": samples were not validated");
      check(two.getDuration()<single.getDuration(),group_name+": two-speed entry is not shorter");

      const double single_peak=peakSpeedNearEnd(single,tcp,1.);
      const double two_peak=peakSpeedNearEnd(two,tcp,zone);
      check(two_peak<=single_peak*1.02+1e-5,group_name+": slow zone faster than single-speed entry ("+
        std::to_string(two_peak)+" > "+std::to_string(single_peak)+" m/s)");
      const double single_last=peakSpeedNearEnd(single,tcp,.01),two_last=peakSpeedNearEnd(two,tcp,.01);

      const Eigen::Isometry3d end=two.getLastWayPoint().getGlobalLinkTransform(tcp);
      check((end.translation()-raw.getLastWayPoint().getGlobalLinkTransform(tcp).translation()).norm()<1e-6,
        group_name+": end point changed");
      check(Eigen::Quaterniond(end.linear()).angularDistance(Eigen::Quaterniond(start.linear()))<1e-6,
        group_name+": orientation changed");

      robot_trajectory::RobotTrajectory untouched(raw,true);
      const size_t before=untouched.getWayPointCount();
      check(!prism_test::twoSpeedEntryTiming(tcp_name,totg,raw,untouched,fast,slow,.20,validate,node->get_logger()) &&
        untouched.getWayPointCount()==before && untouched.getDuration()==0.,group_name+": impossible split accepted");

      std::printf("%s: single=%.3f s two_speed=%.3f s (saved %.3f s)\n"
        "  peak TCP speed: single entry=%.4f m/s, two-speed in last %.0f mm=%.4f m/s\n"
        "  peak TCP speed in last 10 mm: single=%.4f two_speed=%.4f m/s\n",
        group_name.c_str(),single.getDuration(),two.getDuration(),single.getDuration()-two.getDuration(),
        single_peak,zone*1000,two_peak,single_last,two_last);
    }
    {
      check(!prism_test::rehearsalOnly(),"Rehearsal flag set by default");
      {
        prism_test::RehearsalScope disabled(false);
        check(!prism_test::rehearsalOnly(),"Disabled scope enabled rehearsal");
      }
      bool worker=true;
      {
        prism_test::RehearsalScope outer(true);
        {prism_test::RehearsalScope inner(false);check(prism_test::rehearsalOnly(),"Inner scope cleared rehearsal");}
        check(prism_test::rehearsalOnly(),"Nested scope did not restore");
        std::thread([&]{worker=prism_test::rehearsalOnly();}).join();
      }
      check(!worker,"Rehearsal flag leaked into another thread");
      check(!prism_test::rehearsalOnly(),"Scope did not restore the flag");
      std::printf("rehearsal scope: nested, restored, thread-local\n");
    }
    std::printf("TWO SPEED ENTRY CHECK PASSED\n");
  } catch(const std::exception & e) {
    std::fprintf(stderr,"TWO SPEED ENTRY CHECK FAILED: %s\n",e.what());code=1;
  }
  rclcpp::shutdown();
  return code;
}
