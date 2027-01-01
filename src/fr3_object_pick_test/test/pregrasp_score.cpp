// Offline scoring of left-arm pregrasp postures (small-scale experiment).
//
// For each task, many distinct pregrasp IK postures are replayed through the
// left arm's real leg sequence (entry, lift, shelf exit, rise, table approach
// for paired tasks, table crossing), with the runtime straight-path settings:
// 0.1 mm steps, 0.05 rad joint margin (joint5 excluded), 0.02 rad jump limit,
// and the null-space fallback when a baseline leg stops. Each complete
// posture gets three measures:
//   sigma   smallest Jacobian singular value along all legs (distance to a
//           singularity)
//   margin  smallest joint-limit margin along all legs (the runtime carry
//           margin, >= 0.10 rad counts as good)
//   time    estimated motion time: the free move from ready (straight joint
//           interpolation, free-motion scaling 0.45/0.30) plus every leg
//           timed by TOTG at the 0.10 scaling of the runtime carry legs
// Ranking: postures with sigma >= min_sigma and margin >= 0.10 first, by
// estimated time; then the rest by margin. The current seed (parameter
// taskN.seed) is scored the same way and marked.
//
// Collisions: the racks and the table are links of the robot model, so the
// arm is checked against them as in the runtime. The object is added too: on
// the shelf during the entry (only the fingers may touch it), then attached to
// the TCP for every later leg, so the held object is checked against the rack
// opening, the boards and the table. It is shrunk by 1 mm per side so that its
// resting contact with the board does not count. Other objects still on the
// rack (taskN.obstacles, boxes cx cy cz sx sy sz) are world obstacles.
// The time is an estimate of the arm motion only, not of the verification
// pauses; the runtime rehearsal still qualifies every seed.
// Needs the parameter file written by make_score_params.py.
#include <cstdio>
#include <random>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#include <moveit/robot_state/cartesian_interpolator.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.hpp>
#include <geometric_shapes/shapes.h>
#include <rclcpp/rclcpp.hpp>
#include "../src/jacobian_metrics.hpp"
#include "../src/null_space_path.hpp"
namespace jac=prism_test::jacobian;
namespace {
constexpr double kMargin=.05,kJump=.02,kStep=.0001,kGoodMargin=.10;

double margin(const moveit::core::RobotState & s,const moveit::core::JointModelGroup * g) {
  double m=1e9;
  for(const auto & name:g->getVariableNames()) {
    if(name.size()>=7 && name.compare(name.size()-7,7,"_joint5")==0) continue;
    const auto & b=s.getRobotModel()->getVariableBounds(name);
    const double q=s.getVariablePosition(name);
    m=std::min(m,std::min(q-b.min_position_,b.max_position_-q));
  }
  return m;
}
bool valid(const planning_scene::PlanningScene & scene,moveit::core::RobotState & s,const moveit::core::JointModelGroup * g) {
  s.update();
  if(!s.satisfiesBounds(g) || margin(s,g)<kMargin) return false;
  // Whole-state check: the attached object belongs to no group.
  collision_detection::CollisionRequest request;collision_detection::CollisionResult result;
  scene.checkCollision(request,result,s);
  return !result.collision;
}
shapes::ShapePtr objectShape(const std::string & type,const std::vector<double> & d,double shrink) {
  if(type=="cylinder") return std::make_shared<shapes::Cylinder>(d[0]/2-shrink,d[2]-2*shrink);
  return std::make_shared<shapes::Box>(d[0]-2*shrink,d[1]-2*shrink,d[2]-2*shrink);
}

struct Score {bool ok=true;std::string failed;double sigma=1e9,margin=1e9,time=0;int null_space=0;std::vector<double> joints;};

void measure(Score & o,const std::vector<moveit::core::RobotStatePtr> & path,const moveit::core::JointModelGroup * g,
             const moveit::core::LinkModel * tcp) {
  for(const auto & p:path) {
    moveit::core::RobotState s(*p);s.update();
    o.margin=std::min(o.margin,margin(s,g));
    o.sigma=std::min(o.sigma,jac::measures(jac::geometric(s,g,tcp)).min_singular);
  }
}
// Runtime-like timing of a leg: every 8th point, TOTG at the given scaling.
double timed(const std::vector<moveit::core::RobotStatePtr> & path,const moveit::core::RobotModelConstPtr & model,
             const std::string & group,double scale) {
  robot_trajectory::RobotTrajectory t(model,group);
  for(size_t i=0;i<path.size();i+=8) t.addSuffixWayPoint(*path[i],0.);
  if((path.size()-1)%8) t.addSuffixWayPoint(*path.back(),0.);
  if(t.getWayPointCount()<2) return 0.;
  trajectory_processing::TimeOptimalTrajectoryGeneration totg(1e-5,.005,1e-6);
  if(!totg.computeTimeStamps(t,scale,scale)) return 1e9;
  return t.getDuration();
}
// Baseline straight leg (as checkedFinePath), null-space fallback if it stops.
bool leg(const planning_scene::PlanningScene & scene,moveit::core::RobotState & state,const moveit::core::JointModelGroup * g,
         const moveit::core::LinkModel * tcp,const Eigen::Isometry3d & target,std::vector<moveit::core::RobotStatePtr> & path,
         Score & o) {
  const auto check=[&](moveit::core::RobotState * p,const moveit::core::JointModelGroup * group,const double * q) {
    p->setJointGroupPositions(group,q);return valid(scene,*p,group);
  };
  auto start=state;path.clear();
  const double fraction=moveit::core::CartesianInterpolator::computeCartesianPath(&start,g,path,tcp,target,true,
    moveit::core::MaxEEFStep(kStep),moveit::core::CartesianPrecision{.00001,.0001,.00001},check,kinematics::KinematicsQueryOptions());
  bool jump=false;
  for(size_t i=1;fraction>=.999 && i<path.size() && !jump;++i)
    for(const auto & name:g->getVariableNames())
      if(std::abs(path[i]->getVariablePosition(name)-path[i-1]->getVariablePosition(name))>=kJump) {jump=true;break;}
  if(fraction<.999 || path.size()<2 || jump) {
    path.clear();
    const auto r=prism_test::null_space::finePath(scene,state,g,tcp,target,kMargin,path);
    if(!r.ok) return false;
    ++o.null_space;
  }
  state=*path.back();state.update();
  return true;
}
}  // namespace

int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  auto node=std::make_shared<rclcpp::Node>("prism_pregrasp_score",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  int code=0;
  try {
    robot_model_loader::RobotModelLoader loader(node);auto model=loader.getModel();
    if(!model) throw std::runtime_error("Robot model missing");
    const auto * g=model->getJointModelGroup("arm_1");
    const auto * tcp=model->getLinkModel("left_fr3v2_hand_tcp");
    auto scene=std::make_shared<planning_scene::PlanningScene>(model);
    moveit::core::RobotState base(model);base.setToDefaultValues();
    const std::vector<double> ready{0,-.785,0,-2.356,0,1.571,.785};
    base.setJointGroupPositions(model->getJointModelGroup("arm_2"),ready);
    base.setJointGroupPositions(g,ready);base.update();
    const int samples=node->has_parameter("samples") ? static_cast<int>(node->get_parameter("samples").as_int()) : 50;
    const double min_sigma=node->has_parameter("min_sigma") ? node->get_parameter("min_sigma").as_double() : jac::kDefaultMinSigma;
    // Left hand frame of prism_pick_test.cpp: approach along -Y, fingers along X.
    Eigen::Matrix3d hand;
    hand.col(2)=-Eigen::Vector3d::UnitY();hand.col(1)=Eigen::Vector3d::UnitX();hand.col(0)=hand.col(1).cross(hand.col(2));
    const int tasks=static_cast<int>(node->get_parameter("task_count").as_int());
    for(int t=0;t<tasks;++t) {
      const std::string key="task"+std::to_string(t)+".";
      const auto p=node->get_parameter(key+"pick").as_double_array();
      const auto c=node->get_parameter(key+"carry_target").as_double_array();
      const auto st=node->get_parameter(key+"stop").as_double_array();
      const bool paired=node->get_parameter(key+"paired").as_bool();
      const Eigen::Vector3d pick(p[0],p[1],p[2]),carry(c[0],c[1],c[2]),stop(st[0],st[1],st[2]);
      const Eigen::Vector3d pre=pick+Eigen::Vector3d(0,.12,0),up=pick+Eigen::Vector3d(0,0,.04);
      const Eigen::Vector3d out=up+Eigen::Vector3d(0,.12,0),raised(out.x(),out.y(),carry.z());
      std::vector<Eigen::Vector3d> targets{pick,up,out,raised};
      if(paired) targets.push_back(stop);
      targets.push_back(carry);
      Eigen::Isometry3d pre_pose=Eigen::Isometry3d::Identity();pre_pose.translation()=pre;pre_pose.linear()=hand;
      // Task scene: other objects on the rack, and the object to pick.
      auto task_scene=scene->diff();
      const auto shape=node->get_parameter(key+"object_shape").as_string();
      const auto dims=node->get_parameter(key+"object_dimensions").as_double_array();
      if(node->has_parameter(key+"obstacles")) {
        const auto boxes=node->get_parameter(key+"obstacles").as_double_array();
        for(size_t i=0;i+5<boxes.size();i+=6) {
          Eigen::Isometry3d pose=Eigen::Isometry3d::Identity();pose.translation()=Eigen::Vector3d(boxes[i],boxes[i+1],boxes[i+2]);
          task_scene->getWorldNonConst()->addToObject("obstacle"+std::to_string(i/6),
            std::make_shared<shapes::Box>(boxes[i+3],boxes[i+4],boxes[i+5]),pose);
        }
      }
      Eigen::Isometry3d object_pose=Eigen::Isometry3d::Identity();object_pose.translation()=pick;
      task_scene->getWorldNonConst()->addToObject("target",objectShape(shape,dims,.001),object_pose);
      for(const char * finger:{"left_fr3v2_leftfinger","left_fr3v2_rightfinger"})
        task_scene->getAllowedCollisionMatrixNonConst().setEntry("target",finger,true);
      // After the grasp: the object leaves the world and rides on the TCP.
      auto held_scene=task_scene->diff();held_scene->getWorldNonConst()->removeObject("target");
      // Candidates: the current seed (if any), then distinct random IK postures.
      std::vector<moveit::core::RobotState> postures;std::vector<bool> is_seed;
      if(node->has_parameter(key+"seed")) {
        const auto seed=node->get_parameter(key+"seed").as_double_array();
        moveit::core::RobotState s(base);s.setJointGroupPositions(g,seed);s.update();
        if(s.setFromIK(g,pre_pose,tcp->getName(),.05)) {s.update();postures.push_back(s);is_seed.push_back(true);}
      }
      random_numbers::RandomNumberGenerator rng(4321+t);
      for(int attempt=0;attempt<8000 && static_cast<int>(postures.size())<samples;++attempt) {
        moveit::core::RobotState s(base);s.setToRandomPositions(g,rng);
        if(!s.setFromIK(g,pre_pose,tcp->getName(),.05)) continue;
        s.update();
        if(!s.satisfiesBounds(g) || margin(s,g)<.07 || !valid(*task_scene,s,g)) continue;
        bool distinct=true;
        for(const auto & other:postures) {
          double d=0;for(const auto & n:g->getVariableNames()) d=std::max(d,std::abs(other.getVariablePosition(n)-s.getVariablePosition(n)));
          if(d<.05) {distinct=false;break;}
        }
        if(distinct) {postures.push_back(s);is_seed.push_back(false);}
      }
      std::vector<Score> scores;
      for(size_t k=0;k<postures.size();++k) {
        Score o;moveit::core::RobotState state(postures[k]);state.update();
        state.copyJointGroupPositions(g,o.joints);
        // Free move from ready: straight joint interpolation, free-motion scaling.
        {
          robot_trajectory::RobotTrajectory free(model,"arm_1");
          moveit::core::RobotState a(base),b(state);
          for(int i=0;i<=20;++i) {moveit::core::RobotState m(a);a.interpolate(b,i/20.,m);m.update();free.addSuffixWayPoint(m,0.);}
          trajectory_processing::TimeOptimalTrajectoryGeneration totg;
          o.time+=totg.computeTimeStamps(free,.45,.30) ? free.getDuration() : 1e9;
        }
        std::vector<moveit::core::RobotStatePtr> path;
        const char * names[]={"entry","lift","exit","rise","approach","across"};
        for(size_t i=0;i<targets.size() && o.ok;++i) {
          Eigen::Isometry3d target=Eigen::Isometry3d::Identity();target.translation()=targets[i];target.linear()=hand;
          if(i==1) {
            // Grasped: attach the object at its measured offset from the TCP.
            const Eigen::Isometry3d offset=state.getGlobalLinkTransform(tcp).inverse()*object_pose;
            state.attachBody(std::make_unique<moveit::core::AttachedBody>(tcp,"target",Eigen::Isometry3d::Identity(),
              std::vector<shapes::ShapeConstPtr>{objectShape(shape,dims,.001)},EigenSTL::vector_Isometry3d{offset},
              std::set<std::string>{"left_fr3v2_leftfinger","left_fr3v2_rightfinger"},trajectory_msgs::msg::JointTrajectory()));
            state.update();
          }
          if(!leg(i==0 ? *task_scene : *held_scene,state,g,tcp,target,path,o)) {
            o.ok=false;o.failed=names[paired || i<4 ? i : i+1];break;
          }
          measure(o,path,g,tcp);o.time+=timed(path,model,"arm_1",.10);
        }
        scores.push_back(o);
      }
      std::vector<size_t> order(scores.size());for(size_t i=0;i<order.size();++i) order[i]=i;
      const auto good=[&](const Score & s){return s.ok && s.sigma>=min_sigma && s.margin>=kGoodMargin;};
      std::sort(order.begin(),order.end(),[&](size_t a,size_t b){
        const auto & x=scores[a];const auto & y=scores[b];
        if(good(x)!=good(y)) return good(x);
        if(x.ok!=y.ok) return x.ok;
        if(good(x)) return x.time<y.time;
        return x.margin>y.margin;
      });
      int complete=0,qualified=0;
      for(const auto & s:scores) {complete+=s.ok;qualified+=good(s);}
      std::printf("\n=== task %d: %s  (%zu postures, %d complete, %d with sigma >= %.3f and margin >= %.2f)\n",t,
        node->get_parameter(key+"name").as_string().c_str(),scores.size(),complete,qualified,min_sigma,kGoodMargin);
      std::printf("  rank  seed  sigma   margin  est.time  null-space\n");
      for(size_t r=0;r<order.size() && r<12;++r) {
        const auto & s=scores[order[r]];
        if(!s.ok) break;
        std::printf("  %4zu  %4s  %.4f  %.3f   %6.2f s  %d\n",r+1,is_seed[order[r]] ? "*" : "",s.sigma,s.margin,s.time,s.null_space);
      }
      for(size_t r=0;r<order.size();++r) if(is_seed[order[r]]) {
        const auto & s=scores[order[r]];
        if(s.ok) std::printf("  current seed: rank %zu/%zu  sigma %.4f  margin %.3f  est.time %.2f s\n",r+1,order.size(),s.sigma,s.margin,s.time);
        else std::printf("  current seed: incomplete (%s)\n",s.failed.c_str());
      }
      if(!order.empty() && scores[order[0]].ok) {
        std::printf("  best joints:");
        for(double v:scores[order[0]].joints) std::printf(" %.6f",v);
        std::printf("\n");
      }
    }
  } catch(const std::exception & e) {
    std::fprintf(stderr,"PREGRASP SCORE FAILED: %s\n",e.what());code=1;
  }
  rclcpp::shutdown();
  return code;
}
