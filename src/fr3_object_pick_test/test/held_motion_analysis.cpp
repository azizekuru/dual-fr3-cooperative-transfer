// Offline analysis of the right arm's object-in-hand motions (pick lift and
// shelf route legs, including the stationary wrist turn).
//
// The legs are rebuilt from a run log (make_held_params.py): the qualified
// pregrasp joints, the 120 mm grasp entry, the 40 mm lift and the logged
// object-centre targets of every shelf leg, with the object rigidly held as
// in prism_right_pick.cpp boxTarget(). Each leg is a 0.1 mm straight path
// (ArmMotion::checkedFinePath settings), timed like the runtime: every 8th
// point, TOTG (1e-5, 0.005, 1e-6) with the leg's joint scale.
//
// From the TOTG velocities and accelerations of every timed point the
// object-centre motion follows from the Jacobian:
//   v = J qd                                    (linear and angular rows)
// and the acceleration is the change of v over a 25 ms window (+-12.5 ms).
// TOTG's pointwise accelerations jump at switching points; single 5 ms
// samples would report spikes that move the object by nothing.
//
// Retiming: the joint velocity scale (and, in the second variant, also the
// acceleration scale) is raised by bisection while the object stays within
//   linear speed  <= 0.10 m/s, angular speed <= 0.30 rad/s   (CarryLimits)
//   same accel:      accelerations <= 1.05 x this motion's own today
//   accel up to max: accelerations <= the largest of all motions today
// i.e. the object is never moved harder than it already is today.
#include <cstdio>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#include <moveit/robot_state/cartesian_interpolator.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.hpp>
#include <rclcpp/rclcpp.hpp>
#include "../src/jacobian_metrics.hpp"
#include "../src/null_space_path.hpp"
#include "../src/object_timing.hpp"
#include <chrono>
namespace jac=prism_test::jacobian;
namespace {
constexpr double kV=.10,kW=.30;

struct Peaks {double v=0,w=0,a=0,alpha=0,duration=0;bool ok=false;};

// Object-centre point: offset `box` given in the TCP frame.
Peaks analyse(const robot_trajectory::RobotTrajectory & t,const moveit::core::JointModelGroup * g,
              const moveit::core::LinkModel * tcp,const Eigen::Vector3d & box) {
  Peaks p;p.ok=true;p.duration=t.getDuration();
  const auto n=static_cast<Eigen::Index>(g->getVariableCount());
  std::vector<double> time;std::vector<Eigen::Matrix<double,6,1>> twist;
  double clock=0;
  for(size_t i=0;i<t.getWayPointCount();++i) {
    clock+=t.getWayPointDurationFromPrevious(i);
    moveit::core::RobotState s(t.getWayPoint(i));s.update();
    std::vector<double> qd;s.copyJointGroupVelocities(g,qd);
    Eigen::MatrixXd J=jac::geometric(s,g,tcp);
    const Eigen::Vector3d r=s.getGlobalLinkTransform(tcp).linear()*box;   // shift TCP -> object centre
    for(Eigen::Index c=0;c<J.cols();++c) J.block<3,1>(0,c)+=J.block<3,1>(3,c).cross(r);
    const Eigen::Matrix<double,6,1> v=J*Eigen::Map<Eigen::VectorXd>(qd.data(),n);
    time.push_back(clock);twist.push_back(v);
    p.v=std::max(p.v,v.head<3>().norm());p.w=std::max(p.w,v.tail<3>().norm());
  }
  for(size_t i=0,lo=0,hi=0;i<time.size();++i) {
    while(time[i]-time[lo]>.0125) ++lo;
    while(hi+1<time.size() && time[hi+1]-time[i]<=.0125) ++hi;
    const double dt=time[hi]-time[lo];
    if(dt<.02) continue;   // window not complete (trajectory ends)
    const Eigen::Matrix<double,6,1> a=(twist[hi]-twist[lo])/dt;
    p.a=std::max(p.a,a.head<3>().norm());p.alpha=std::max(p.alpha,a.tail<3>().norm());
  }
  return p;
}

robot_trajectory::RobotTrajectory reduced(const std::vector<moveit::core::RobotStatePtr> & points,
                                          const moveit::core::RobotModelConstPtr & model,const std::string & group) {
  robot_trajectory::RobotTrajectory t(model,group);
  for(size_t i=0;i+1<points.size();i+=8) t.addSuffixWayPoint(*points[i],0);
  t.addSuffixWayPoint(*points.back(),0);
  return t;
}

Peaks timed(const robot_trajectory::RobotTrajectory & raw,double vs,double as,const moveit::core::JointModelGroup * g,
            const moveit::core::LinkModel * tcp,const Eigen::Vector3d & box) {
  const std::array<std::array<double,3>,3> variants{{{1e-5,.005,1e-6},{2e-5,.005,1e-5},{5e-6,.0025,1e-6}}};
  for(const auto & v:variants) {
    robot_trajectory::RobotTrajectory t(raw,true);
    trajectory_processing::TimeOptimalTrajectoryGeneration totg(v[0],v[1],v[2]);
    if(totg.computeTimeStamps(t,std::min(1.,vs),std::min(1.,as))) return analyse(t,g,tcp,box);
  }
  return {};
}

bool within(const Peaks & p,double a_ref,double alpha_ref) {
  return p.ok && p.v<=kV && p.w<=kW && p.a<=a_ref*1.001+1e-9 && p.alpha<=alpha_ref*1.001+1e-9;
}

// Largest velocity scale in [low, 1] that keeps the object within the limits.
double searchVelocity(const robot_trajectory::RobotTrajectory & raw,double low,double as,double a_ref,double alpha_ref,
                      const moveit::core::JointModelGroup * g,const moveit::core::LinkModel * tcp,const Eigen::Vector3d & box,Peaks & best) {
  best=timed(raw,low,as,g,tcp,box);
  if(!within(best,a_ref,alpha_ref)) return low;
  double lo=low,hi=1.;
  if(auto top=timed(raw,hi,as,g,tcp,box);within(top,a_ref,alpha_ref)) {best=top;return hi;}
  for(int it=0;it<14;++it) {
    const double mid=std::sqrt(lo*hi);
    const auto p=timed(raw,mid,as,g,tcp,box);
    if(within(p,a_ref,alpha_ref)) {lo=mid;best=p;} else hi=mid;
  }
  return lo;
}

struct Leg {std::string name;Eigen::Isometry3d target;double scale;double logged;};
}  // namespace

int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  auto node=std::make_shared<rclcpp::Node>("prism_held_motion_analysis",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  int code=0;
  try {
    robot_model_loader::RobotModelLoader loader(node);auto model=loader.getModel();
    if(!model) throw std::runtime_error("Robot model missing");
    const auto * g=model->getJointModelGroup("arm_2");
    const auto * tcp=model->getLinkModel("right_fr3v2_hand_tcp");
    planning_scene::PlanningScene scene(model);
    const std::vector<double> ready{0,-.785,0,-2.356,0,1.571,.785};
    const int tasks=static_cast<int>(node->get_parameter("held.task_count").as_int());
    struct Row {std::string task,name;double scale,logged;Peaks now;Eigen::Vector3d box;robot_trajectory::RobotTrajectory raw;};
    std::vector<Row> rows;
    for(int k=0;k<tasks;++k) {
      const std::string key="held.task"+std::to_string(k)+".";
      const auto pre=node->get_parameter(key+"pregrasp").as_double_array();
      const auto start_box=node->get_parameter(key+"box").as_double_array();
      const auto legs=node->get_parameter(key+"legs").as_double_array();      // x y z yaw_deg per leg
      const auto logged=node->get_parameter(key+"logged").as_double_array();  // lift, legs
      moveit::core::RobotState state(model);state.setToDefaultValues();
      state.setJointGroupPositions(model->getJointModelGroup("arm_1"),ready);
      state.setJointGroupPositions(g,pre);state.update();
      // Grasp: 120 mm along the approach axis (TCP z) from the pregrasp.
      Eigen::Isometry3d grasp=state.getGlobalLinkTransform(tcp);
      grasp.translation()+=.12*grasp.linear().col(2);
      const Eigen::Vector3d box_world(start_box[0],start_box[1],start_box[2]);
      const Eigen::Vector3d box=grasp.linear().transpose()*(box_world-grasp.translation());  // object centre in TCP frame
      std::printf("\n=== task %d: object centre in the TCP frame (%.4f, %.4f, %.4f) m\n",k,box.x(),box.y(),box.z());
      std::vector<Leg> plan;
      plan.push_back({"entry (empty)",grasp,.03,0.});
      Eigen::Isometry3d lift=grasp;lift.translation().z()+=.04;
      plan.push_back({"pick lift",lift,.02,logged[0]});
      Eigen::Isometry3d hand=lift;
      for(size_t i=0;i*4+3<legs.size();++i) {
        const Eigen::Vector3d centre(legs[i*4],legs[i*4+1],legs[i*4+2]);
        const Eigen::Matrix3d R=Eigen::AngleAxisd(legs[i*4+3]*M_PI/180,Eigen::Vector3d::UnitZ()).toRotationMatrix()*hand.linear();
        Eigen::Isometry3d target=Eigen::Isometry3d::Identity();target.linear()=R;target.translation()=centre-R*box;
        const bool turn=std::abs(legs[i*4+3])>1e-6;
        plan.push_back({turn ? "shelf leg "+std::to_string(i+1)+" (wrist turn)" : "shelf leg "+std::to_string(i+1),target,.03,logged[i+1]});
        hand=target;
      }
      for(const auto & leg:plan) {
        std::vector<moveit::core::RobotStatePtr> points;
        moveit::core::RobotState start(state);
        const auto valid=[&](moveit::core::RobotState * p,const moveit::core::JointModelGroup * group,const double * q) {
          p->setJointGroupPositions(group,q);p->update();
          return p->satisfiesBounds(group) && fr3_cooperative_control::ArmMotion::jointLimitMargin(*p,group)>=.05 &&
                 !scene.isStateColliding(*p,group->getName());
        };
        const double fraction=moveit::core::CartesianInterpolator::computeCartesianPath(&start,g,points,tcp,leg.target,true,
          moveit::core::MaxEEFStep(.0001),moveit::core::CartesianPrecision{1e-5,1e-4,1e-5},valid,kinematics::KinematicsQueryOptions());
        if(fraction<.999) {
          const auto r=prism_test::null_space::finePath(scene,state,g,tcp,leg.target,.05,points);
          if(!r.ok) throw std::runtime_error("task "+std::to_string(k)+" "+leg.name+": no straight path ("+r.reason+")");
        }
        state=*points.back();state.update();
        if(leg.logged<=0.) continue;   // the grasp entry is not an object-in-hand motion
        auto raw=reduced(points,model,"arm_2");
        rows.push_back({"task"+std::to_string(k),leg.name,leg.scale,leg.logged,timed(raw,leg.scale,leg.scale,g,tcp,box),box,raw});
      }
    }
    double a_ref=0,alpha_ref=0;
    for(const auto & r:rows) {a_ref=std::max(a_ref,r.now.a);alpha_ref=std::max(alpha_ref,r.now.alpha);}
    std::printf("\nlargest object acceleration in today's motions: linear %.4f m/s^2, angular %.4f rad/s^2\n",a_ref,alpha_ref);
    const double a_limit=node->has_parameter("held.a_limit") ? node->get_parameter("held.a_limit").as_double() : a_ref;
    const double alpha_limit=node->has_parameter("held.alpha_limit") ? node->get_parameter("held.alpha_limit").as_double() : alpha_ref;
    std::printf("limits for retiming: speed <= %.2f m/s, %.2f rad/s; acceleration <= %.3f m/s^2, %.3f rad/s^2\n\n",
      kV,kW,a_limit,alpha_limit);
    std::printf("%-6s %-26s %6s %7s | %7s %7s %8s %8s | %-18s | %-24s\n","task","motion","log s","model s",
      "v m/s","w rad/s","a m/s2","al r/s2","same accel: s (vel)","accel limit: s (vel,acc)");
    double sum_log=0,sum_now=0,sum_a=0,sum_b=0,sum_c=0;
    for(auto & r:rows) {
      Peaks a,b;
      // A: acceleration scale unchanged, faster cruise only.
      const double vs=searchVelocity(r.raw,r.scale,r.scale,1.05*std::max(r.now.a,1e-6),1.05*std::max(r.now.alpha,1e-6),g,tcp,r.box,a);
      // B: acceleration scale also raised (bisection), object acceleration up
      // to the chosen limits (default: today's maximum).
      double best_as=r.scale,best_vs=vs;b=a;
      double lo=r.scale,hi=1.;
      for(int it=0;it<10;++it) {
        const double as=std::sqrt(lo*hi);
        Peaks trial;const double v2=searchVelocity(r.raw,r.scale,as,a_limit,alpha_limit,g,tcp,r.box,trial);
        if(within(trial,a_limit,alpha_limit)) {lo=as;if(trial.duration<b.duration) {b=trial;best_as=as;best_vs=v2;}} else hi=as;
      }
      // C: the runtime search of src/object_timing.hpp (a few TOTG runs).
      prism_test::object_timing::Limits limits;limits.a=a_limit;limits.alpha=alpha_limit;
      robot_trajectory::RobotTrajectory fast(r.raw.getRobotModel(),"arm_2");
      const auto t0=std::chrono::steady_clock::now();
      const auto c=prism_test::object_timing::retime(r.raw,r.scale,limits,g,tcp,r.box,fast);
      const double wall=std::chrono::duration<double>(std::chrono::steady_clock::now()-t0).count();
      std::printf("%-6s %-26s %6.2f %7.2f | %7.3f %7.3f %8.4f %8.4f | %6.2f (%.3f)     | %6.2f (%.3f, %.3f) | runtime %6.2f s (%.2f s wall)\n",
        r.task.c_str(),r.name.c_str(),r.logged,r.now.duration,r.now.v,r.now.w,r.now.a,r.now.alpha,
        a.duration,vs,b.duration,best_vs,best_as,c.ok ? c.after.duration : r.now.duration,wall);
      sum_c+=c.ok ? c.after.duration : r.now.duration;
      sum_log+=r.logged;sum_now+=r.now.duration;sum_a+=a.duration;sum_b+=b.duration;
    }
    std::printf("\ntotal: logged %.1f s, model %.1f s, same accel %.1f s, with accel limit %.1f s, runtime search %.1f s\n",sum_log,sum_now,sum_a,sum_b,sum_c);
  } catch(const std::exception & e) {
    std::fprintf(stderr,"HELD MOTION ANALYSIS FAILED: %s\n",e.what());code=1;
  }
  rclcpp::shutdown();
  return code;
}
