#include <algorithm>
#include <array>
#include <condition_variable>
#include <deque>
#include <future>
#include <limits>
#include <set>
#include <thread>
#include "queue_motion_client.hpp"
#include "sim_deadline.hpp"
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <moveit/planning_scene/planning_scene.h>

namespace fc=fr3_cooperative_control;
using namespace std::chrono_literals;
using fc::require;
using Action=prism_test::QueueMotionClient::Action;
using Handle=rclcpp_action::ServerGoalHandle<Action>;
using Trajectory=trajectory_msgs::msg::JointTrajectory;
using Point=trajectory_msgs::msg::JointTrajectoryPoint;
using Follow=control_msgs::action::FollowJointTrajectory;

namespace {
double seconds(const Point & point) {
  return rclcpp::Duration(point.time_from_start).seconds();
}

struct TimedPath {
  Trajectory trajectory;
  double scale=1.;
  double duration() const {return seconds(trajectory.points.back())*scale;}

  Point sample(double time) const {
    const auto & points=trajectory.points;
    time=std::clamp(time/scale,0.,seconds(points.back()));
    auto end=std::upper_bound(points.begin(),points.end(),time,
      [](double value,const Point & point){return value<seconds(point);});
    if(end==points.end()) end=points.end()-1;
    if(end==points.begin()) ++end;
    const auto & b=*end;
    const auto & a=*(end-1);
    const double dt=seconds(b)-seconds(a);
    const double u=std::clamp((time-seconds(a))/dt,0.,1.);
    Point result;
    for(size_t j=0;j<a.positions.size();++j) {
      const double d=b.positions[j]-a.positions[j];
      double c1=d,c2=0.,c3=0.,c4=0.,c5=0.;
      if(!a.velocities.empty()) {
        c1=a.velocities[j]*dt;
        const double v=b.velocities[j]*dt;
        c2=3.*d-2.*c1-v;
        c3=-2.*d+c1+v;
        if(!a.accelerations.empty()) {
          c2=.5*a.accelerations[j]*dt*dt;
          const double displacement=d-c1-c2;
          const double velocity=v-c1-2.*c2;
          const double acceleration=b.accelerations[j]*dt*dt-2.*c2;
          c3=10.*displacement-4.*velocity+.5*acceleration;
          c4=-15.*displacement+7.*velocity-acceleration;
          c5=6.*displacement-3.*velocity+.5*acceleration;
        }
      }
      result.positions.push_back(a.positions[j]+u*(c1+u*(c2+u*(c3+u*(c4+u*c5)))));
      result.velocities.push_back((c1+u*(2.*c2+u*(3.*c3+u*(4.*c4+u*5.*c5))))/(dt*scale));
      result.accelerations.push_back((2.*c2+u*(6.*c3+u*(12.*c4+20.*u*c5)))/std::pow(dt*scale,2));
    }
    return result;
  }
};

void validateInput(const Trajectory & trajectory) {
  require(trajectory.joint_names.size()==7 && trajectory.points.size()>=2 &&
          seconds(trajectory.points.front())==0.,"Expected a seven-joint trajectory starting at zero time");
  const auto & first=trajectory.points.front();
  double previous=-1.;
  for(const auto & point:trajectory.points) {
    require(seconds(point)>previous && std::isfinite(seconds(point)),"Non-increasing trajectory time");
    previous=seconds(point);
    require(point.positions.size()==7 && point.velocities.size()==first.velocities.size() &&
            point.accelerations.size()==first.accelerations.size(),"Inconsistent trajectory fields");
    for(const auto * values:{&point.positions,&point.velocities,&point.accelerations})
      require((values->empty() || values->size()==7) &&
              std::all_of(values->begin(),values->end(),[](double value){return std::isfinite(value);}),
              "Invalid trajectory values");
    require(point.accelerations.empty() || !point.velocities.empty(),"Acceleration requires velocity");
  }
}

bool leftArm(const Trajectory & trajectory) {
  return !trajectory.joint_names.empty() && trajectory.joint_names.front().rfind("left_",0)==0;
}

void apply(moveit::core::RobotState & state,const TimedPath & path,double time) {
  state.setVariablePositions(path.trajectory.joint_names,path.sample(time).positions);
}

moveit_msgs::msg::RobotTrajectory merge(const std::vector<TimedPath> & paths) {
  moveit_msgs::msg::RobotTrajectory command;
  auto & merged=command.joint_trajectory;
  std::set<int64_t> knots;
  for(const auto & path:paths) {
    const auto & names=path.trajectory.joint_names;
    merged.joint_names.insert(merged.joint_names.end(),names.begin(),names.end());
    for(const auto & point:path.trajectory.points)
      knots.insert(static_cast<int64_t>(std::llround(seconds(point)*path.scale*1e9)));
  }
  for(const auto time:knots) {
    Point waypoint;
    waypoint.time_from_start=rclcpp::Duration(std::chrono::nanoseconds(time));
    for(const auto & path:paths) {
      const auto sample=path.sample(double(time)/1e9);
      waypoint.positions.insert(waypoint.positions.end(),sample.positions.begin(),sample.positions.end());
      waypoint.velocities.insert(waypoint.velocities.end(),sample.velocities.begin(),sample.velocities.end());
      waypoint.accelerations.insert(waypoint.accelerations.end(),sample.accelerations.begin(),sample.accelerations.end());
    }
    merged.points.push_back(std::move(waypoint));
  }
  return command;
}
}

class QueueMotionExecutor {
public:
  explicit QueueMotionExecutor(const rclcpp::Node::SharedPtr & node)
  : node_(node),motion_(node,fc::ArmNames("left"),fc::MotionProfile{}) {
    independent_=node_->has_parameter("independent") && node_->get_parameter("independent").as_bool();
    if(node_->has_parameter("stop_distance")) stop_distance_=node_->get_parameter("stop_distance").as_double();
    require(stop_distance_>=.01 && stop_distance_<=.20,"Invalid arm stop distance");
    const auto name=node_->get_parameter("queue_motion_action").as_string();
    server_=rclcpp_action::create_server<Action>(node_,name,
      [this](const auto &,const auto & goal) {
        try {
          validateInput(goal->trajectory.joint_trajectory);
          require(goal->controller_names==std::vector<std::string>{"pair"} ||
                  (independent_ && goal->controller_names==std::vector<std::string>{"solo"}),"Invalid queue execution mode");
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        } catch(const std::exception & error) {
          RCLCPP_ERROR(node_->get_logger(),"QUEUE MOTION REFUSED: %s",error.what());
          return rclcpp_action::GoalResponse::REJECT;
        }
      },
      [](const auto &){return rclcpp_action::CancelResponse::ACCEPT;},
      [this](const auto & goal) {
        std::lock_guard<std::mutex> guard(mutex_);
        if(independent_) {
          // Zone-lock mode: every goal (paired or not) runs on its own arm.
          arm_queue_[leftArm(goal->get_goal()->trajectory.joint_trajectory) ? 0 : 1].push_back(goal);
          arm_changed_.notify_all();
          return;
        }
        pending_.push_back(goal);
        changed_.notify_one();
      });
  }

  void run() {
    motion_.connect();
    require(motion_.group().startStateMonitor(20),"Queue joint monitor unavailable");
    if(independent_) {runIndependent();return;}
    while(rclcpp::ok()) {
      auto goals=take();
      if(goals.empty()) continue;
      auto result=std::make_shared<Action::Result>();
      try {
        result->error_code.val=execute(goals).val;
        require(result->error_code.val==moveit_msgs::msg::MoveItErrorCodes::SUCCESS,"Controller execution failed");
        ++segment_;
        for(auto & goal:goals) goal->succeed(result);
      } catch(const std::exception & error) {
        RCLCPP_ERROR(node_->get_logger(),"QUEUE MOTION FAILED: %s",error.what());
        result->error_code.val=moveit_msgs::msg::MoveItErrorCodes::FAILURE;
        for(auto & goal:goals) {
          if(goal->is_canceling()) goal->canceled(result);
          else goal->abort(result);
        }
        return;
      }
    }
  }

private:
  std::vector<std::shared_ptr<Handle>> take() {
    std::unique_lock<std::mutex> guard(mutex_);
    changed_.wait_for(guard,50ms);
    for(auto it=pending_.begin();it!=pending_.end();++it) {
      if(!(*it)->is_canceling()) continue;
      auto result=std::make_shared<Action::Result>();
      result->error_code.val=moveit_msgs::msg::MoveItErrorCodes::PREEMPTED;
      (*it)->canceled(result);
      pending_.erase(it);
      return {};
    }
    if(pending_.size()==2 &&
       leftArm(pending_[0]->get_goal()->trajectory.joint_trajectory)!=
       leftArm(pending_[1]->get_goal()->trajectory.joint_trajectory)) {
      auto pair=std::move(pending_);
      pending_.clear();
      return pair;
    }
    return {};
  }

  moveit::core::MoveItErrorCode execute(const std::vector<std::shared_ptr<Handle>> & goals) {
    auto & group=motion_.group();
    planning_scene::PlanningScene scene(group.getRobotModel());
    require(scene.setPlanningSceneMsg(motion_.sceneSnapshot()),"Cannot import queue planning scene");
    const auto start=group.getCurrentState(2);
    require(bool(start),"Fresh queue execution state unavailable");
    auto state=scene.getCurrentState();
    std::vector<TimedPath> paths;
    double duration=0.;
    // A declared hold (every point at the start pose) lets one arm stand
    // while the other moves, e.g. the left arm already parked at its next
    // pregrasp. It is still collision-checked over the combined timeline.
    size_t holds=0;
    for(const auto & goal:goals) {
      TimedPath path{goal->get_goal()->trajectory.joint_trajectory};
      bool hold=true;
      for(const auto & point:path.trajectory.points)
        for(size_t i=0;i<point.positions.size() && i<path.trajectory.points.front().positions.size();++i)
          hold=hold && std::abs(point.positions[i]-path.trajectory.points.front().positions[i])<1e-9;
      holds+=hold;
      const auto * joints=state.getJointModelGroup(leftArm(path.trajectory) ? "arm_1" : "arm_2");
      require(joints && path.trajectory.joint_names==joints->getVariableNames(),"Queue goal joints do not match a single arm");
      for(size_t i=0;i<path.trajectory.joint_names.size();++i)
        require(std::abs(start->getVariablePosition(path.trajectory.joint_names[i])-
                        path.trajectory.points.front().positions[i])<.007,"Queue goal start is stale");
      require(path.trajectory.points.front().accelerations.size()==7,"Paired goals require quintic trajectory data");
      duration=std::max(duration,path.duration());
      paths.push_back(std::move(path));
    }
    require(holds<paths.size(),"Every paired goal is a hold");
    if(holds) RCLCPP_INFO(node_->get_logger(),"PAIRED HOLD: segment=%u one arm stands while the other moves",segment_);
    require(duration>0. && duration<120.,"Queue trajectory duration is out of range");
    for(auto & path:paths) path.scale=duration/path.duration();
    const auto check=[&] {
      state.update();
      require(!scene.isStateColliding(state),"Queue trajectory has a collision in the combined scene");
    };
    // Check synchronized positions and bounded controller phase skew.
    for(double time=0.;time<duration+.01;time+=.02) {
      apply(state,paths[0],time);
      for(double skew:{-.06,0.,.06}) {
        apply(state,paths[1],time+skew);
        check();
      }
    }
    for(const auto & path:paths) apply(state,path,duration);
    check();
    auto command=merge(paths);
    RCLCPP_INFO(node_->get_logger(),"PAIRED START: segment=%u duration=%.3f sim s",segment_,duration);
    auto execution=std::async(std::launch::async,[&]{return group.execute(command);});
    prism_test::SimDeadline deadline(node_->get_clock(),5.*duration+30.);
    std::array<std::vector<double>,2> previous;
    unsigned overlap_samples=0;
    try {
      while(execution.wait_for(50ms)!=std::future_status::ready) {
        require(rclcpp::ok(),"Queue execution interrupted");deadline.check("Queue execution deadline expired");
        for(const auto & goal:goals) require(!goal->is_canceling(),"Queue actor canceled motion");
        {
          const auto observed=group.getCurrentState(1);
          require(bool(observed),"Paired execution lost joint feedback");
          bool both_moved=true;
          for(size_t arm=0;arm<2;++arm) {
            const auto & names=paths[arm].trajectory.joint_names;
            std::vector<double> positions;
            for(const auto & name:names) positions.push_back(observed->getVariablePosition(name));
            double movement=0.;
            if(previous[arm].size()==positions.size())
              for(size_t j=0;j<positions.size();++j)
                movement=std::max(movement,std::abs(positions[j]-previous[arm][j]));
            both_moved=both_moved && movement>1e-5;
            state.setVariablePositions(names,positions);
            previous[arm]=std::move(positions);
          }
          check();
          if(both_moved) ++overlap_samples;
        }
      }
      const auto result=execution.get();
      if(result==moveit::core::MoveItErrorCode::SUCCESS) {
        require(holds || overlap_samples>=3,"Paired pickup and carry did not both move");
        RCLCPP_INFO(node_->get_logger(),"PAIRED PASSED: segment=%u overlap_samples=%u",segment_,overlap_samples);
      }
      return result;
    } catch(...) {
      group.stop();
      if(execution.valid()) execution.wait();
      throw;
    }
  }


  // ---- Zone-lock mode (opt-in, parameter "independent") -------------------
  // The arms move independently: each arm has its own worker and its goals
  // go straight to that arm's trajectory controller, so both arms can move at
  // once (MoveIt here executes one trajectory at a time). The shared table is
  // guarded by the coordinator gates; this executor adds an arm-versus-arm
  // check of every path before it starts and a live distance watch.
  // Live arm-to-arm stop distance (m). 0.01 by default; 0.05 with the
  // realistic speed profile, which covers the command latency and braking
  // distance of a real arm at the faster speeds.
  static constexpr double kMinStopDistance=.01;
  double stop_distance_=kMinStopDistance;
  bool independent_=false;
  std::array<std::deque<std::shared_ptr<Handle>>,2> arm_queue_;
  std::condition_variable arm_changed_;
  std::array<rclcpp_action::Client<Follow>::SharedPtr,2> follow_;
  std::mutex active_mutex_;
  std::array<rclcpp_action::ClientGoalHandle<Follow>::SharedPtr,2> active_;
  std::array<bool,2> busy_{false,false};
  std::mutex scene_mutex_;
  static const char * armName(size_t arm) {return arm==0 ? "left" : "right";}

  void runIndependent() {
    for(size_t arm=0;arm<2;++arm) {
      follow_[arm]=rclcpp_action::create_client<Follow>(node_,arm==0 ? "/arm_1_controller/follow_joint_trajectory" :
                                                                       "/arm_2_controller/follow_joint_trajectory");
      require(follow_[arm]->wait_for_action_server(30s),std::string("Trajectory controller unavailable: ")+armName(arm));
    }
    RCLCPP_INFO(node_->get_logger(),"ZONE LOCK EXECUTOR: arms move independently; arm-versus-arm path check and %.0f mm live stop distance",
      stop_distance_*1000);
    std::thread left([this]{worker(0);}),right([this]{worker(1);});
    left.join();right.join();
  }

  void worker(size_t arm) {
    while(rclcpp::ok()) {
      std::shared_ptr<Handle> goal;
      {
        std::unique_lock<std::mutex> guard(mutex_);
        arm_changed_.wait_for(guard,50ms,[&]{return !arm_queue_[arm].empty();});
        if(arm_queue_[arm].empty()) continue;
        goal=arm_queue_[arm].front();arm_queue_[arm].pop_front();
      }
      auto result=std::make_shared<Action::Result>();
      try {
        executeSolo(arm,goal);
        result->error_code.val=moveit_msgs::msg::MoveItErrorCodes::SUCCESS;
        goal->succeed(result);
      } catch(const std::exception & error) {
        RCLCPP_ERROR(node_->get_logger(),"SOLO MOTION FAILED: arm=%s %s",armName(arm),error.what());
        result->error_code.val=moveit_msgs::msg::MoveItErrorCodes::FAILURE;
        if(goal->is_canceling()) goal->canceled(result);
        else goal->abort(result);
      }
      {std::lock_guard<std::mutex> guard(active_mutex_);busy_[arm]=false;active_[arm].reset();}
    }
  }

  bool otherBusy(size_t arm) {
    std::lock_guard<std::mutex> guard(active_mutex_);
    return busy_[1-arm];
  }

  // A scene of the current world plus an ACM that allows every pair except a
  // left-side body (left arm links, anything attached to them) against a
  // right-side body: only arm-versus-arm contacts count here. Each actor
  // already checks its own motion against the racks, table and objects.
  struct ArmScene {
    std::shared_ptr<planning_scene::PlanningScene> scene;
    collision_detection::AllowedCollisionMatrix acm;
  };
  ArmScene armScene() {
    ArmScene out;
    out.scene=std::make_shared<planning_scene::PlanningScene>(motion_.group().getRobotModel());
    {
      std::lock_guard<std::mutex> guard(scene_mutex_);
      require(out.scene->setPlanningSceneMsg(motion_.sceneSnapshot()),"Cannot import zone-lock planning scene");
    }
    std::array<std::vector<std::string>,2> side;
    for(const auto & name:out.scene->getRobotModel()->getLinkModelNamesWithCollisionGeometry()) {
      out.acm.setDefaultEntry(name,true);
      if(name.rfind("left_fr3v2_",0)==0) side[0].push_back(name);
      else if(name.rfind("right_fr3v2_",0)==0) side[1].push_back(name);
    }
    std::vector<const moveit::core::AttachedBody *> attached;
    out.scene->getCurrentState().getAttachedBodies(attached);
    for(const auto * body:attached) {
      out.acm.setDefaultEntry(body->getName(),true);
      const auto & link=body->getAttachedLinkName();
      if(link.rfind("left_fr3v2_",0)==0) side[0].push_back(body->getName());
      else if(link.rfind("right_fr3v2_",0)==0) side[1].push_back(body->getName());
    }
    for(const auto & a:side[0]) for(const auto & b:side[1]) out.acm.setEntry(a,b,false);
    return out;
  }
  static double armDistance(const ArmScene & arms,const moveit::core::RobotState & state) {
    collision_detection::DistanceRequest request;collision_detection::DistanceResult result;
    request.acm=&arms.acm;request.enable_signed_distance=true;
    arms.scene->getCollisionEnv()->distanceSelf(request,result,state);
    return result.minimum_distance.distance;
  }
  static bool armsCollide(const ArmScene & arms,const moveit::core::RobotState & state) {
    collision_detection::CollisionRequest request;collision_detection::CollisionResult result;
    arms.scene->checkSelfCollision(request,result,state,arms.acm);
    return result.collision;
  }
  // Smallest arm-to-arm distance along the path (every waypoint and
  // interpolated states <= 0.01 rad apart) against the other arm where it is
  // now. Returns early once the distance is below `floor`.
  double pathDistance(const ArmScene & arms,const Trajectory & trajectory,double floor) {
    auto state=arms.scene->getCurrentState();
    const auto & points=trajectory.points;
    double closest=std::numeric_limits<double>::infinity();
    for(size_t i=0;i<points.size();++i) {
      const auto & b=points[i].positions;
      const auto & a=i ? points[i-1].positions : b;
      double delta=0;for(size_t j=0;j<b.size();++j) delta=std::max(delta,std::abs(b[j]-a[j]));
      const int steps=std::max(1,static_cast<int>(std::ceil(delta/.01)));
      for(int k=1;k<=steps;++k) {
        std::vector<double> q(b.size());
        for(size_t j=0;j<b.size();++j) q[j]=a[j]+(b[j]-a[j])*double(k)/steps;
        state.setVariablePositions(trajectory.joint_names,q);state.update();
        closest=std::min(closest,armDistance(arms,state));
        if(closest<floor) return closest;
      }
    }
    return closest;
  }
  // Every waypoint and interpolated states (<= 0.01 rad apart) against the
  // other arm where it is now.
  bool pathClear(const ArmScene & arms,const Trajectory & trajectory) {
    auto state=arms.scene->getCurrentState();
    const auto & points=trajectory.points;
    for(size_t i=0;i<points.size();++i) {
      const auto & b=points[i].positions;
      const auto & a=i ? points[i-1].positions : b;
      double delta=0;for(size_t j=0;j<b.size();++j) delta=std::max(delta,std::abs(b[j]-a[j]));
      const int steps=std::max(1,static_cast<int>(std::ceil(delta/.01)));
      for(int k=1;k<=steps;++k) {
        std::vector<double> q(b.size());
        for(size_t j=0;j<b.size();++j) q[j]=a[j]+(b[j]-a[j])*double(k)/steps;
        state.setVariablePositions(trajectory.joint_names,q);state.update();
        if(armsCollide(arms,state)) return false;
      }
    }
    return true;
  }
  void emergencyStop() {
    std::lock_guard<std::mutex> guard(active_mutex_);
    for(size_t arm=0;arm<2;++arm) if(active_[arm]) follow_[arm]->async_cancel_goal(active_[arm]);
  }

  void executeSolo(size_t arm,const std::shared_ptr<Handle> & goal) {
    const auto & trajectory=goal->get_goal()->trajectory.joint_trajectory;
    auto & group=motion_.group();
    const auto start=group.getCurrentState(2);
    require(bool(start),"Fresh solo execution state unavailable");
    const auto * joints=start->getJointModelGroup(arm==0 ? "arm_1" : "arm_2");
    require(joints && trajectory.joint_names==joints->getVariableNames(),"Solo goal joints do not match one arm");
    for(size_t i=0;i<trajectory.joint_names.size();++i)
      require(std::abs(start->getVariablePosition(trajectory.joint_names[i])-trajectory.points.front().positions[i])<.007,
        "Solo goal start is stale");
    bool hold=true;
    for(const auto & point:trajectory.points)
      for(size_t i=0;i<point.positions.size();++i)
        hold=hold && std::abs(point.positions[i]-trajectory.points.front().positions[i])<1e-9;
    if(hold) {
      RCLCPP_INFO(node_->get_logger(),"SOLO HOLD: arm=%s stands; nothing sent",armName(arm));
      return;
    }
    const double duration=seconds(trajectory.points.back());
    // Admission: if the path meets the other arm where it is now, wait for
    // that arm to finish its current motion and check again.
    auto arms=armScene();
    // With a stop distance above the minimum, a path must also keep that
    // distance from the other arm; otherwise the arm waits before it starts
    // instead of being stopped halfway. Next to a standing other arm, a
    // collision-free path closer than that is still allowed; that motion then
    // keeps the minimum live stop distance (the path was checked against it).
    double live_stop=stop_distance_;
    if(stop_distance_>kMinStopDistance) {
      double path_min=pathDistance(arms,trajectory,stop_distance_);
      if(path_min<stop_distance_ && otherBusy(arm)) {
        RCLCPP_WARN(node_->get_logger(),"SOLO WAIT: arm=%s path passes %.3f m from the moving %s arm (stop distance %.3f m); waiting for it",
          armName(arm),path_min,armName(1-arm),stop_distance_);
        prism_test::SimDeadline wait(node_->get_clock(),120.);
        while(otherBusy(arm)) {
          require(rclcpp::ok() && !goal->is_canceling(),"Solo wait interrupted");
          wait.check("Other arm did not finish");
          std::this_thread::sleep_for(50ms);
        }
        arms=armScene();
        path_min=pathDistance(arms,trajectory,stop_distance_);
      }
      if(path_min<stop_distance_) {
        require(path_min>kMinStopDistance,"Solo path comes closer than "+std::to_string(kMinStopDistance)+" m to the other arm");
        live_stop=kMinStopDistance;
        RCLCPP_WARN(node_->get_logger(),"SOLO CLOSE PASS: arm=%s passes %.3f m from the standing %s arm; live stop %.3f m for this motion",
          armName(arm),path_min,armName(1-arm),live_stop);
      }
    }
    if(!pathClear(arms,trajectory)) {
      require(otherBusy(arm),"Solo path collides with the stationary other arm");
      RCLCPP_WARN(node_->get_logger(),"SOLO WAIT: arm=%s path meets the moving %s arm; waiting for it",armName(arm),armName(1-arm));
      prism_test::SimDeadline wait(node_->get_clock(),120.);
      while(otherBusy(arm)) {
        require(rclcpp::ok() && !goal->is_canceling(),"Solo wait interrupted");
        wait.check("Other arm did not finish");
        std::this_thread::sleep_for(50ms);
      }
      arms=armScene();
      require(pathClear(arms,trajectory),"Solo path collides with the other arm");
    }
    Follow::Goal request;request.trajectory=trajectory;
    request.trajectory.header.stamp=builtin_interfaces::msg::Time();  // start now
    auto sent=follow_[arm]->async_send_goal(request);
    require(sent.wait_for(5s)==std::future_status::ready,"Trajectory controller did not acknowledge");
    auto handle=sent.get();
    require(bool(handle),"Trajectory controller rejected the solo trajectory");
    // Busy only while the controller runs a motion (never while waiting).
    {std::lock_guard<std::mutex> guard(active_mutex_);active_[arm]=handle;busy_[arm]=true;}
    auto outcome=follow_[arm]->async_get_result(handle);
    RCLCPP_INFO(node_->get_logger(),"SOLO START: arm=%s duration=%.3f sim s",armName(arm),duration);
    prism_test::SimDeadline deadline(node_->get_clock(),5.*duration+30.);
    auto state=arms.scene->getCurrentState();
    double closest=std::numeric_limits<double>::infinity();
    try {
      while(outcome.wait_for(50ms)!=std::future_status::ready) {
        require(rclcpp::ok(),"Solo execution interrupted");deadline.check("Solo execution deadline expired");
        require(!goal->is_canceling(),"Queue actor canceled motion");
        const auto observed=group.getCurrentState(1);
        require(bool(observed),"Solo execution lost joint feedback");
        for(const char * name:{"arm_1","arm_2"}) {
          std::vector<double> q;observed->copyJointGroupPositions(name,q);state.setJointGroupPositions(name,q);
        }
        state.update();
        const double distance=armDistance(arms,state);
        closest=std::min(closest,distance);
        if(distance<live_stop) {
          emergencyStop();
          throw std::runtime_error("Arms closer than "+std::to_string(live_stop)+" m ("+std::to_string(distance)+" m); both stopped");
        }
      }
    } catch(...) {
      follow_[arm]->async_cancel_goal(handle);
      throw;
    }
    const auto wrapped=outcome.get();
    require(wrapped.code==rclcpp_action::ResultCode::SUCCEEDED && wrapped.result &&
            wrapped.result->error_code==Follow::Result::SUCCESSFUL,
            "Trajectory controller failed the solo trajectory");
    RCLCPP_INFO(node_->get_logger(),"SOLO PASSED: arm=%s duration=%.3f sim s closest_arm_distance=%.3f m",armName(arm),duration,closest);
  }

  unsigned segment_=0;
  rclcpp::Node::SharedPtr node_;
  fc::ArmMotion motion_;
  rclcpp_action::Server<Action>::SharedPtr server_;
  std::mutex mutex_;
  std::condition_variable changed_;
  std::vector<std::shared_ptr<Handle>> pending_;
};

int main(int argc,char ** argv) {
  rclcpp::init(argc,argv);
  auto node=std::make_shared<rclcpp::Node>("queue_motion_executor",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  std::thread spin([&]{executor.spin();});
  int code=0;
  try {QueueMotionExecutor(node).run();}
  catch(const std::exception & error) {
    RCLCPP_ERROR(node->get_logger(),"QUEUE MOTION EXECUTOR ERROR: %s",error.what());
    code=1;
  }
  executor.cancel();
  spin.join();
  rclcpp::shutdown();
  return code;
}
