// Offline comparison of straight-line path generators for the left arm.
//
// baseline : MoveIt CartesianInterpolator, exactly as ArmMotion::checkedFinePath
//            (0.1 mm steps, KDL IK, 0.05 rad joint margin, 0.02 rad jump limit).
// ns-limit : Jacobian null-space redundancy resolution. Each 0.1 mm step follows
//            the line with q' = J+ x' and uses the 7th degree of freedom,
//            (I - J+ J) z, to move a joint away from its limit, but only once
//            it is closer than 0.25 rad; otherwise the path is the plain
//            minimum-norm solution.
// fallback : baseline, and ns-limit only for a leg on which baseline stops.
// joint-across : the table crossing is not a straight line: a fresh goal posture
//            (all joints >= 0.07 rad from their limits, closest to the current
//            one) is reached by a straight move in joint space. The hand keeps
//            neither the line nor its exact orientation, so the hand tilt and
//            the drop below the lower end height are measured on every sample.
//            Every other leg is the baseline straight line.
//
// Every method has to pass the same per-point checks: joint bounds, a 0.05 rad
// joint-limit margin (joint5 excluded, as in the runtime), self-collision and
// the 0.02 rad jump limit. Shelves and the table are NOT in this offline
// scene: environment collisions are checked later by the runtime as before.
//
// For each mixed task the left arm's real leg sequence is replayed from many
// random pregrasp IK postures: entry, lift, shelf exit, rise, table approach,
// table crossing. Needs the parameter file written by make_params.py.
#include <chrono>
#include <cstdio>
#include <map>
#include <random>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#include <moveit/robot_state/cartesian_interpolator.hpp>
#include <rclcpp/rclcpp.hpp>
#include "../src/jacobian_metrics.hpp"
#include "../src/null_space_path.hpp"
namespace jac=prism_test::jacobian;
namespace {
using Clock=std::chrono::steady_clock;
constexpr double kMargin=.05,kJump=.02,kStep=.0001;

struct Leg {std::string name;Eigen::Vector3d target;};
struct Outcome {
  bool ok=true;std::string failed_leg,cause;
  double min_margin=1e9,min_sigma=1e9,joint_travel=0.,seconds=0.,max_tilt=0.,max_drop=0.,max_yaw=0.;
};

double margin(const moveit::core::RobotState & s,const moveit::core::JointModelGroup * g,std::string * joint=nullptr) {
  double m=1e9;
  for(const auto & name:g->getVariableNames()) {
    if(name.size()>=7 && name.compare(name.size()-7,7,"_joint5")==0) continue;
    const auto & b=s.getRobotModel()->getVariableBounds(name);
    const double q=s.getVariablePosition(name);
    const double d=std::min(q-b.min_position_,b.max_position_-q);
    if(d<m) {m=d;if(joint) *joint=name;}
  }
  return m;
}

// Same per-point checks for every method. Returns an empty string if valid.
std::string check(const planning_scene::PlanningScene & scene,moveit::core::RobotState & s,
                  const moveit::core::JointModelGroup * g) {
  s.update();
  if(!s.satisfiesBounds(g)) return "bounds";
  std::string joint;
  if(margin(s,g,&joint)<kMargin) return "margin "+joint.substr(joint.size()-6);
  if(scene.isStateColliding(s,g->getName())) return "self-collision";
  return "";
}

void record(Outcome & o,const moveit::core::RobotState & a,const moveit::core::RobotState & b,
            const moveit::core::JointModelGroup * g,const moveit::core::LinkModel * tcp) {
  double travel=0.;
  for(const auto & name:g->getVariableNames())
    travel=std::max(travel,std::abs(b.getVariablePosition(name)-a.getVariablePosition(name)));
  o.joint_travel+=travel;
  moveit::core::RobotState fresh(b);fresh.update();  // interpolator states may have stale transforms
  o.min_margin=std::min(o.min_margin,margin(fresh,g));
  o.min_sigma=std::min(o.min_sigma,jac::measures(jac::geometric(fresh,g,tcp)).min_singular);
}

// ---- baseline: MoveIt Cartesian interpolation, as checkedFinePath -----------
bool baselineLeg(const planning_scene::PlanningScene & scene,moveit::core::RobotState & state,
                 const moveit::core::JointModelGroup * g,const moveit::core::LinkModel * tcp,
                 const Eigen::Isometry3d & target,Outcome & o) {
  std::string reason;
  const auto valid=[&](moveit::core::RobotState * p,const moveit::core::JointModelGroup * group,const double * q) {
    p->setJointGroupPositions(group,q);
    reason=check(scene,*p,group);
    return reason.empty();
  };
  std::vector<moveit::core::RobotStatePtr> path;
  auto start=state;
  const double fraction=moveit::core::CartesianInterpolator::computeCartesianPath(
    &state,g,path,tcp,target,true,moveit::core::MaxEEFStep(kStep),
    moveit::core::CartesianPrecision{.00001,.0001,.00001},valid,kinematics::KinematicsQueryOptions());
  if(fraction<.999 || path.size()<2) {
    // As ArmMotion::diagnoseFineStop: take the next 0.5 mm step without checks.
    moveit::core::RobotState last(path.empty() ? start : *path.back());last.update();
    const Eigen::Isometry3d from=last.getGlobalLinkTransform(tcp);
    const double distance=(target.translation()-from.translation()).norm();
    const double f=std::min(1.,.0005/std::max(distance,1e-6));
    Eigen::Isometry3d next=Eigen::Isometry3d::Identity();
    next.translation()=from.translation()+f*(target.translation()-from.translation());
    next.linear()=Eigen::Quaterniond(from.linear()).slerp(f,Eigen::Quaterniond(target.linear())).toRotationMatrix();
    if(!last.setFromIK(g,next,tcp->getName(),.05)) {o.cause="ik";return false;}
    const auto why=check(scene,last,g);
    o.cause=why.empty() ? (reason.empty() ? "ik" : reason) : why;
    return false;
  }
  for(size_t i=1;i<path.size();++i) {
    for(const auto & name:g->getVariableNames())
      if(std::abs(path[i]->getVariablePosition(name)-path[i-1]->getVariablePosition(name))>=kJump) {
        o.cause="jump";return false;
      }
    record(o,*path[i-1],*path[i],g,tcp);
  }
  state=*path.back();state.update();
  return true;
}

// ---- joint-across: joint-space move to a fresh goal posture ------------------
bool jointLeg(const planning_scene::PlanningScene & scene,moveit::core::RobotState & state,
              const moveit::core::JointModelGroup * g,const moveit::core::LinkModel * tcp,
              const Eigen::Isometry3d & target,double tilt_limit,random_numbers::RandomNumberGenerator & rng,Outcome & o) {
  state.update();
  const Eigen::Matrix3d start_rotation=state.getGlobalLinkTransform(tcp).linear();
  const double floor_z=std::min(state.getGlobalLinkTransform(tcp).translation().z(),target.translation().z());
  std::vector<double> from;state.copyJointGroupPositions(g,from);
  const auto distance=[&](const moveit::core::RobotState & s) {
    std::vector<double> q;s.copyJointGroupPositions(g,q);
    double d=0;for(size_t j=0;j<q.size();++j) d=std::max(d,std::abs(q[j]-from[j]));return d;
  };
  // Goal candidates, as ArmMotion::validIks: margin >= 0.07, collision free, distinct.
  std::vector<moveit::core::RobotState> goals;
  for(int attempt=0;attempt<300 && goals.size()<15;++attempt) {
    moveit::core::RobotState s(state);
    if(attempt>0) s.setToRandomPositions(g,rng);   // attempt 0 is seeded with the current posture
    if(!s.setFromIK(g,target,tcp->getName(),.02)) continue;
    s.update();
    if(!s.satisfiesBounds(g) || margin(s,g)<.07 || scene.isStateColliding(s,g->getName())) continue;
    bool distinct=true;
    for(const auto & other:goals) {
      std::vector<double> a,b;other.copyJointGroupPositions(g,a);s.copyJointGroupPositions(g,b);
      double d=0;for(size_t j=0;j<a.size();++j) d=std::max(d,std::abs(a[j]-b[j]));
      if(d<.05) {distinct=false;break;}
    }
    if(distinct) goals.push_back(s);
  }
  if(goals.empty()) {o.cause="no goal posture";return false;}
  std::sort(goals.begin(),goals.end(),[&](const auto & a,const auto & b){return distance(a)<distance(b);});
  std::string last="tilt";
  for(const auto & goal:goals) {
    std::vector<double> to;goal.copyJointGroupPositions(g,to);
    const int steps=std::max(2,static_cast<int>(std::ceil(distance(goal)/.002)));
    Outcome trial=o;moveit::core::RobotState previous(state),s(state);
    double tilt=0,drop=0,yaw=0;std::string why;
    for(int k=1;k<=steps && why.empty();++k) {
      std::vector<double> q(from.size());
      for(size_t j=0;j<q.size();++j) q[j]=from[j]+(to[j]-from[j])*k/steps;
      s.setJointGroupPositions(g,q);why=check(scene,s,g);
      if(!why.empty()) break;
      const auto & x=s.getGlobalLinkTransform(tcp);
      // Tilt: how far the carried object's vertical axis leans; turning about
      // the vertical (yaw) does not tip it and is reported separately.
      const Eigen::Vector3d up=x.linear()*(start_rotation.transpose()*Eigen::Vector3d::UnitZ());
      tilt=std::max(tilt,std::acos(std::clamp(up.z(),-1.,1.)));
      const Eigen::Matrix3d r=start_rotation.transpose()*x.linear();
      yaw=std::max(yaw,Eigen::AngleAxisd(r).angle());
      drop=std::max(drop,floor_z-x.translation().z());
      if(tilt>tilt_limit) why="tilt";
      record(trial,previous,s,g,tcp);previous=s;
    }
    if(!why.empty()) {last=why;continue;}
    trial.max_tilt=std::max(trial.max_tilt,tilt);trial.max_yaw=std::max(trial.max_yaw,yaw);trial.max_drop=std::max(trial.max_drop,drop);
    o=trial;state=goal;state.update();return true;
  }
  o.cause=last;return false;
}

// ---- null-space: the runtime fallback, src/null_space_path.hpp -------------
bool nullSpaceLeg(const planning_scene::PlanningScene & scene,moveit::core::RobotState & state,
                  const moveit::core::JointModelGroup * g,const moveit::core::LinkModel * tcp,
                  const Eigen::Isometry3d & target,Outcome & o) {
  std::vector<moveit::core::RobotStatePtr> path;
  const auto r=prism_test::null_space::finePath(scene,state,g,tcp,target,kMargin,path);
  if(!r.ok) {o.cause=r.reason.rfind("joint margin",0)==0 ? "margin "+r.reason.substr(r.reason.size()-7,6) : r.reason;return false;}
  for(size_t i=1;i<path.size();++i) record(o,*path[i-1],*path[i],g,tcp);
  state=*path.back();state.update();
  return true;
}

struct Stats {int runs=0,ok=0,rescued=0;std::vector<double> margin,sigma,travel,tilt,drop,yaw;double seconds=0.;std::map<std::string,int> causes;};
double median(std::vector<double> v) {if(v.empty()) return NAN;std::sort(v.begin(),v.end());return v[v.size()/2];}
double minimum(const std::vector<double> & v) {return v.empty() ? NAN : *std::min_element(v.begin(),v.end());}
}  // namespace

int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  auto node=std::make_shared<rclcpp::Node>("prism_fine_path_benchmark",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  int code=0;
  try {
    robot_model_loader::RobotModelLoader loader(node);auto model=loader.getModel();
    if(!model) throw std::runtime_error("Robot model missing");
    const auto * g=model->getJointModelGroup("arm_1");
    const auto * tcp=model->getLinkModel("left_fr3v2_hand_tcp");
    planning_scene::PlanningScene scene(model);
    moveit::core::RobotState base(model);base.setToDefaultValues();
    const std::vector<double> ready{0,-.785,0,-2.356,0,1.571,.785};
    base.setJointGroupPositions(model->getJointModelGroup("arm_2"),ready);
    base.setJointGroupPositions(g,ready);base.update();
    const int samples=node->has_parameter("samples") ? static_cast<int>(node->get_parameter("samples").as_int()) : 40;
    // Left hand frame of prism_pick_test.cpp: approach along -Y, fingers along X.
    Eigen::Matrix3d hand;
    hand.col(2)=-Eigen::Vector3d::UnitY();hand.col(1)=Eigen::Vector3d::UnitX();hand.col(0)=hand.col(1).cross(hand.col(2));
    const std::vector<std::string> methods=node->has_parameter("methods") ? node->get_parameter("methods").as_string_array() :
      std::vector<std::string>{"baseline","ns-limit","fallback","joint-across"};
    const double tilt_limit=(node->has_parameter("tilt_limit_deg") ? node->get_parameter("tilt_limit_deg").as_double() : 2.)*M_PI/180.;
    random_numbers::RandomNumberGenerator goal_rng(99);
    std::map<std::string,Stats> total;
    const int tasks=static_cast<int>(node->get_parameter("task_count").as_int());
    for(int t=0;t<tasks;++t) {
      const auto p=node->get_parameter("task"+std::to_string(t)+".pick").as_double_array();
      const auto c=node->get_parameter("task"+std::to_string(t)+".carry_target").as_double_array();
      const auto st=node->get_parameter("task"+std::to_string(t)+".stop").as_double_array();
      const Eigen::Vector3d pick(p[0],p[1],p[2]),carry(c[0],c[1],c[2]),stop(st[0],st[1],st[2]);
      const Eigen::Vector3d pre=pick+Eigen::Vector3d(0,.12,0),up=pick+Eigen::Vector3d(0,0,.04);
      const Eigen::Vector3d out=up+Eigen::Vector3d(0,.12,0),raised(out.x(),out.y(),carry.z());
      // Task 0 has no pipeline stop (not a paired pickup).
      std::vector<Leg> legs{{"entry",pick},{"lift",up},{"exit",out},{"rise",raised}};
      if(t>0) legs.push_back({"approach",stop});
      legs.push_back({"across",carry});
      // Random pregrasp IK postures, as ArmMotion::validIks (margin >= 0.07, no collision).
      random_numbers::RandomNumberGenerator rng(1234+t);
      Eigen::Isometry3d pre_pose=Eigen::Isometry3d::Identity();pre_pose.translation()=pre;pre_pose.linear()=hand;
      std::vector<moveit::core::RobotState> postures;
      // Collect three times as many as needed, then keep those closest to the
      // ready posture: the runtime tries the closest candidates first.
      for(int attempt=0;attempt<6000 && static_cast<int>(postures.size())<3*samples;++attempt) {
        moveit::core::RobotState s(base);
        s.setToRandomPositions(g,rng);
        if(!s.setFromIK(g,pre_pose,tcp->getName(),.05)) continue;
        s.update();
        if(!s.satisfiesBounds(g) || margin(s,g)<.07 || scene.isStateColliding(s,"arm_1")) continue;
        bool distinct=true;
        for(const auto & other:postures) {
          double d=0;for(const auto & n:g->getVariableNames()) d=std::max(d,std::abs(other.getVariablePosition(n)-s.getVariablePosition(n)));
          if(d<.05) {distinct=false;break;}
        }
        if(distinct) postures.push_back(s);
      }
      const auto distance=[&](const moveit::core::RobotState & s) {
        double d=0;for(size_t j=0;j<ready.size();++j) d=std::max(d,std::abs(s.getVariablePosition(g->getVariableNames()[j])-ready[j]));
        return d;
      };
      std::sort(postures.begin(),postures.end(),[&](const auto & a,const auto & b){return distance(a)<distance(b);});
      if(static_cast<int>(postures.size())>samples) postures.erase(postures.begin()+samples,postures.end());
      std::printf("\n=== task %d: %s  (%zu distinct pregrasp postures)\n",t,
        node->get_parameter("task"+std::to_string(t)+".name").as_string().c_str(),postures.size());
      for(const auto & method:methods) {
        Stats stats;
        for(const auto & posture:postures) {
          Outcome o;moveit::core::RobotState state(posture);state.update();
          const auto begin=Clock::now();
          for(const auto & leg:legs) {
            Eigen::Isometry3d target=Eigen::Isometry3d::Identity();target.translation()=leg.target;target.linear()=hand;
            bool ok;
            if(method=="baseline") ok=baselineLeg(scene,state,g,tcp,target,o);
            else if(method=="ns-limit") ok=nullSpaceLeg(scene,state,g,tcp,target,o);
            else if(method=="joint-across") ok=leg.name=="across" ? jointLeg(scene,state,g,tcp,target,tilt_limit,goal_rng,o) :
              baselineLeg(scene,state,g,tcp,target,o);
            else {  // fallback: the baseline leg, and the null-space leg only if it stops
              const moveit::core::RobotState leg_start(state);const Outcome before=o;
              ok=baselineLeg(scene,state,g,tcp,target,o);
              if(!ok) {state=leg_start;o=before;ok=nullSpaceLeg(scene,state,g,tcp,target,o);if(ok) ++stats.rescued;}
            }
            if(!ok) {o.ok=false;o.failed_leg=leg.name;break;}
          }
          o.seconds=std::chrono::duration<double>(Clock::now()-begin).count();
          ++stats.runs;stats.seconds+=o.seconds;
          if(o.ok) {++stats.ok;stats.margin.push_back(o.min_margin);stats.sigma.push_back(o.min_sigma);stats.travel.push_back(o.joint_travel);
            stats.tilt.push_back(o.max_tilt*180./M_PI);stats.drop.push_back(o.max_drop*1000.);stats.yaw.push_back(o.max_yaw*180./M_PI);}
          else ++stats.causes[o.failed_leg+": "+o.cause];
        }
        std::printf("  %-9s complete %2d/%2d | min margin med %.3f worst %.3f | min sigma med %.4f worst %.4f | joint travel med %.2f rad | %.2f s/posture\n",
          method.c_str(),stats.ok,stats.runs,median(stats.margin),minimum(stats.margin),median(stats.sigma),minimum(stats.sigma),
          median(stats.travel),stats.seconds/std::max(1,stats.runs));
        if(method=="joint-across") std::printf("              hand tilt deg med %.2f worst %.2f | drop below lower end mm med %.1f worst %.1f\n",
          median(stats.tilt),stats.tilt.empty() ? NAN : *std::max_element(stats.tilt.begin(),stats.tilt.end()),
          median(stats.drop),stats.drop.empty() ? NAN : *std::max_element(stats.drop.begin(),stats.drop.end()));
        if(method=="joint-across") std::printf("              total hand rotation deg med %.1f worst %.1f\n",
          median(stats.yaw),stats.yaw.empty() ? NAN : *std::max_element(stats.yaw.begin(),stats.yaw.end()));
        if(method=="fallback") std::printf("              null-space legs used: %d\n",stats.rescued);
        for(const auto & [cause,count]:stats.causes) std::printf("              failed %2d x  %s\n",count,cause.c_str());
        auto & all=total[method];all.runs+=stats.runs;all.ok+=stats.ok;all.seconds+=stats.seconds;
        all.margin.insert(all.margin.end(),stats.margin.begin(),stats.margin.end());
        all.sigma.insert(all.sigma.end(),stats.sigma.begin(),stats.sigma.end());
        all.travel.insert(all.travel.end(),stats.travel.begin(),stats.travel.end());
      }
    }
    std::printf("\n=== all tasks\n");
    for(const auto & method:methods) {
      const auto & s=total[method];
      std::printf("  %-9s complete %3d/%3d (%.0f%%) | min margin med %.3f | min sigma med %.4f worst %.4f | joint travel med %.2f rad\n",
        method.c_str(),s.ok,s.runs,100.*s.ok/std::max(1,s.runs),median(s.margin),median(s.sigma),minimum(s.sigma),median(s.travel));
    }
  } catch(const std::exception & e) {
    std::fprintf(stderr,"FINE PATH BENCHMARK FAILED: %s\n",e.what());code=1;
  }
  rclcpp::shutdown();
  return code;
}
