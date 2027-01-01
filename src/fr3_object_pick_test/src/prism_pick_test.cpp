#include "queue_motion_client.hpp"
// Isolated physical prism qualification. Shared motion helpers are unchanged.
#include <future>
#include <optional>
#include <sstream>
#include <iomanip>
#include <fstream>
#include <cstdio>
#include <thread>
#include <mutex>
#include <limits>
#include <control_msgs/action/gripper_command.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <moveit/robot_state/attached_body.hpp>
#include "fr3_cooperative_control/arm_motion.hpp"
#include "left_park_evidence.hpp"
#include "fr3_cooperative_control/box_tracker.hpp"
#include "fr3_cooperative_control/contact_monitor.hpp"
#include "fr3_cooperative_control/controllers.hpp"
#include "checked_timing.hpp"
#include "free_motion.hpp"
#include "finger_settle.hpp"
#include "table_timing_policy.hpp"
#include "verification_windows.hpp"
#include "prism_grasp_geometry.hpp"
#include "table_gate_latch.hpp"
#include "sim_deadline.hpp"
#include "jacobian_metrics.hpp"
#include "null_space_path.hpp"
#include "object_timing.hpp"
#include "posture_rank.hpp"
#include "motion_constants.hpp"
namespace fc = fr3_cooperative_control;
using namespace std::chrono_literals;
using fc::require;
using fc::Pose;
using fc::Wall;
static fc::ContactPolicy placementPolicy() {
  fc::ContactPolicy p;p.support_collision="table_top_collision_pedestal";
  p.seat_allows_support_only=true;p.support_label="PRISM PEDESTAL CONTACT";return p;
}

// Same dual action protocol and 20 N effort as the baseline. Its grasp validator
// is cube-specific (18.5--22 mm); this validator instead checks a 60 mm prism.
class PrismHand {
  using Action = control_msgs::action::GripperCommand;
  rclcpp::Node::SharedPtr node_;
  std::array<rclcpp_action::Client<Action>::SharedPtr, 2> clients_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_;
  std::mutex mutex_;
  std::array<double, 2> q_{};
  std::array<Wall::time_point, 2> stamps_{};
public:
  explicit PrismHand(rclcpp::Node::SharedPtr n): node_(n) {
    sub_ = n->create_subscription<sensor_msgs::msg::JointState>("/joint_states", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex_);
        for (size_t i=0; i<m->name.size() && i<m->position.size(); ++i)
          for (int j=0;j<2;++j) if(m->name[i]=="left_fr3v2_finger_joint"+std::to_string(j+1)) {
            q_[j]=m->position[i];stamps_[j]=Wall::now();
          }
      });
    clients_ = {rclcpp_action::create_client<Action>(n,"/left_gripper_controller/gripper_cmd"),
      rclcpp_action::create_client<Action>(n,"/left_gripper_finger2_controller/gripper_cmd")};
  }
  void command(bool close,double position=-1,double width=.06) {
    const double contact_position=width/2.;
    if(position<0) position=contact_position+(close ? -.0005 : .002);
    require(position>=contact_position-.0005 && position<=.04,"Invalid prism finger command");
    Action::Goal goal;goal.command.position=position;goal.command.max_effort=20;
    std::array<rclcpp_action::ClientGoalHandle<Action>::SharedPtr,2> handles;
    for(int i=0;i<2;++i) {
      require(clients_[i]->wait_for_action_server(30s),"Prism gripper unavailable");
      auto f=clients_[i]->async_send_goal(goal);
      require(f.wait_for(5s)==std::future_status::ready,"Prism gripper goal timeout");
      handles[i]=f.get();require(bool(handles[i]),"Prism gripper rejected goal");
    }
    for(int i=0;i<2;++i) {
      auto f=clients_[i]->async_get_result(handles[i]);
      if(f.wait_for(30s)!=std::future_status::ready) {
        for(int j=0;j<2;++j) clients_[j]->async_cancel_goal(handles[j]);
        throw std::runtime_error("Prism gripper result timeout");
      }
      const auto r=f.get();
      require(r.code==rclcpp_action::ResultCode::SUCCEEDED ||
        (close && r.code==rclcpp_action::ResultCode::ABORTED && r.result && r.result->stalled),
        "Prism gripper action failed");
    }
    const bool adaptive=node_->has_parameter("adaptive_fingers") && node_->get_parameter("adaptive_fingers").as_bool();
    std::unique_lock<std::mutex> lock(mutex_);
    const auto start=Wall::now();
    // Short checks (opt-in): at most 250 ms; the opening checks below still run.
    const bool short_checks=node_->has_parameter("short_checks") && node_->get_parameter("short_checks").as_bool();
    const bool early=prism_test::waitForFingers(lock,adaptive,stamps_,q_,close,contact_position,position,
      std::chrono::milliseconds(short_checks ? 250 : 500));
    if(adaptive) RCLCPP_INFO(node_->get_logger(),"FINGER SETTLE: early=%d wait_ms=%.1f",early,
      std::chrono::duration<double,std::milli>(Wall::now()-start).count());
    for(int i=0;i<2;++i) {
      require(Wall::now()-stamps_[i]<1s,"Prism finger state stale");
      require(close ? q_[i]>contact_position-.0015 && q_[i]<contact_position+.002 : std::abs(q_[i]-position)<.001,
        "Prism measured finger opening unexpected");
    }
    RCLCPP_INFO(node_->get_logger(),"PRISM FINGERS: %.3f / %.3f mm",q_[0]*1000,q_[1]*1000);
  }
};

class Test {
  rclcpp::Node::SharedPtr n_;
  prism_test::QueueMotionClient paired_{n_};
  prism_test::QueueMotionClient solo_{n_,"queue_solo_action","solo"};
  const fc::ObjectBinding binding_=fc::objectBindingFromNode(n_);
  const std::string object_id_=binding_.id;
  fc::ArmNames names_{"left"};
  fc::BoxTracker tracker_;
  fc::ContactMonitor contacts_;
  fc::ArmMotion motion_;
  PrismHand hand_;
  Eigen::Vector3d dims_;
  bool cylinder_=false;
  double support_;
  double front_;
  Eigen::Vector3d expected_;
  Eigen::Vector3d reference_;
  Eigen::Quaterniond refq_;
  double drift_=0,angle_=0;
  Pose initial_;
  bool carrying_=false;
  bool source_cleared_=false;
  std::string stage_;
  bool reduce_table_timing_points_=false;
  bool reduce_alignment_timing_=false;
  bool adaptive_across_timing_=false;
  bool pause_before_table_=false;
  bool defer_table_plan_=false;
  bool pipeline_=false,staged_=false;
  bool early_table_=false;
  Eigen::Vector3d stop_;
  int table_wait_seconds_=60;
  std::string table_gate_service_;
  enum class HeldPath {vertical_lift, shelf_exit, table_carry, table_alignment, table_seat};
  double alignment_scale_=.03;
  double entry_scale_=.03;
  double lift_scale_=.02;
  prism_test::TwoSpeedEntry two_speed_entry_;
  bool geometry_rehearsal_=false;
  // Park overlap: this node plans while the park actor still brings the left
  // arm to ready. Snapshots assume ready; the first motion waits for the
  // physically verified park (fresh, stationary ready state).
  prism::LeftParkEvidence park_evidence_;
  std::mutex park_mutex_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr park_sub_;
  void awaitPark() {
    if(!motion_.assumingJoints()) return;
    motion_.clearAssumedJoints();
    const auto begin=Wall::now();const auto deadline=begin+120s;bool ready=false;
    while(rclcpp::ok() && Wall::now()<deadline) {
      {std::lock_guard<std::mutex> lock(park_mutex_);
        ready=park_evidence_.ready(std::chrono::duration<double>(Wall::now().time_since_epoch()).count());}
      if(ready) break;
      std::this_thread::sleep_for(50ms);
    }
    require(ready,"Left park overlap: fresh stationary ready state not observed");
    motion_.checkStartState("PRISM PARKED START");
    RCLCPP_INFO(n_->get_logger(),"LEFT PARK OVERLAP: park verified after %.1f s wait; planning from the measured ready state",
      std::chrono::duration<double>(Wall::now()-begin).count());
  }
  bool null_space_fallback_=false;
  // Left preplanning (opt-in, FR3_LEFT_PREPLAN=1): while a held leg executes,
  // the next one is planned in the background from its planned end state. It
  // is used only if the arm then stands within 0.003 rad of that start;
  // otherwise, or if that planning failed, the leg is planned again as before.
  bool left_preplan_=false;
  struct Preplan {std::future<robot_trajectory::RobotTrajectory> trajectory;Pose goal;};
  std::optional<Preplan> align_preplan_;
  bool object_timing_=false;
  prism_test::object_timing::Limits object_limits_;
  bool compact_routes_=false;
  // Smallest Jacobian singular value along the rehearsed paths of one posture.
  prism_test::jacobian::SigmaWatch sigma_watch_;
  double min_sigma_=prism_test::jacobian::kDefaultMinSigma;
  double retreat_scale_=.04;
  double shelf_exit_scale_=.03;
  Eigen::Vector3d table_center_,table_size_,carry_target_;
  std::vector<std::array<double,6>> environment_;
  bool table_monitor_=false;
  double min_table_bottom_=std::numeric_limits<double>::infinity();
  Eigen::Vector3d place_center_,place_size_;
  double place_surface_;
  bool seating_monitor_=false;
  bool release_monitor_=false;
  Pose release_reference_;
  double release_slip_=0,release_tilt_=0;
  double place_yaw_=0;
  using Scene = std::shared_ptr<planning_scene::PlanningScene>;
  Scene scene() {
    auto s=std::make_shared<planning_scene::PlanningScene>(motion_.group().getRobotModel());
    s->setPlanningSceneMsg(motion_.sceneSnapshot());return s;
  }
  moveit_msgs::msg::CollisionObject object(const Pose & p) {
    moveit_msgs::msg::CollisionObject o;o.id=object_id_;o.header.frame_id="world";o.operation=o.ADD;
    shape_msgs::msg::SolidPrimitive shape;
    if(cylinder_) {
      shape.type=shape.CYLINDER;shape.dimensions={dims_.z(),dims_.x()/2.};
    } else {
      shape.type=shape.BOX;shape.dimensions={dims_.x(),dims_.y(),dims_.z()};
    }
    o.primitives={shape};o.primitive_poses={p};return o;
  }
  Eigen::Vector3d halfExtents(const Eigen::Matrix3d & rotation) const {
    return prism_test::halfExtents(rotation,dims_,cylinder_);
  }
  double bottom(const Pose & p) {
    return p.position.z-halfExtents(fc::rotation(p).toRotationMatrix()).z();
  }
  double tilt(const Pose & p) {
    return std::acos(std::clamp(fc::rotation(p).toRotationMatrix()(2,2),-1.,1.));
  }
  bool supported() {
    const auto box=contacts_.support(),table=contacts_.surfaceBox("TABLE");
    const auto now=Wall::now();const int64_t sim=n_->now().nanoseconds();
    return box.seen && table.seen && now-box.wall<1s && now-table.wall<1s &&
      sim>=box.sim && sim-box.sim<250000000 && sim>=table.sim && sim-table.sim<250000000;
  }
  void releasedSample() {
    const auto p=tracker_.fresh();
    release_slip_=std::max(release_slip_,(fc::point(p)-fc::point(release_reference_)).norm());
    release_tilt_=std::max(release_tilt_,tilt(p));
    require(supported() && !contacts_.robotTouched("TABLE") && !contacts_.unexpected() &&
      release_slip_<.002 && (fc::point(p)-place_center_).head<2>().norm()<.003 &&
      std::abs(p.position.z-place_center_.z())<.001 && release_tilt_<.01745,
      "Released prism outside placement/support tolerances");
  }
  void supportWindow(double seconds) {
    const auto start=n_->now();prism_test::SimDeadline clock_guard(n_->get_clock(),30.,30.);
    while((n_->now()-start).seconds()<seconds) {
      require(rclcpp::ok(),"Prism support interrupted");clock_guard.check("Prism support simulation clock timeout");
      const auto p=tracker_.fresh();
      require(supported(),"Prism support not continuously verified by both sensors");
      require(std::abs(bottom(p)-place_surface_)<.0003 && tilt(p)<.00873 &&
        (fc::point(p)-place_center_).head<2>().norm()<.003,"Prism not level and seated on pedestal");
      require(!contacts_.unexpected() && !contacts_.carryContact() && !contacts_.robotTouched("TABLE"),
        "Unexpected contact during prism support verification");
      if(release_monitor_) releasedSample();
      std::this_thread::sleep_for(windows_.poll);
    }
    RCLCPP_INFO(n_->get_logger(),"PRISM SUPPORT VERIFIED: %.1f sim s, gap=%.4f mm",seconds,
      (bottom(tracker_.fresh())-place_surface_)*1000);
  }
  void syncAttachment(const Pose & box,const Pose & tcp) {
    moveit_msgs::msg::AttachedCollisionObject a;a.link_name=names_.tcp;
    a.touch_links={names_.left_finger,names_.right_finger};a.object=object(box);
    a.object.header.frame_id=names_.tcp;
    const auto q=fc::rotation(tcp).inverse()*fc::rotation(box);
    const Eigen::Vector3d p=fc::rotation(tcp).inverse()*(fc::point(box)-fc::point(tcp));
    Pose relative;relative.position.x=p.x();relative.position.y=p.y();relative.position.z=p.z();
    relative.orientation.w=q.w();relative.orientation.x=q.x();relative.orientation.y=q.y();relative.orientation.z=q.z();
    a.object.primitive_poses={relative};
    require(motion_.scene().applyAttachedCollisionObject(a),"Could not synchronize exact held prism");
  }
  bool overTable(const Eigen::Vector3d & center,const Eigen::Vector3d & half) const {
    return std::abs(center.x()-table_center_.x())<=table_size_.x()/2+half.x()+.03 &&
      std::abs(center.y()-table_center_.y())<=table_size_.y()/2+half.y()+.03;
  }
  void carryGeometry(const Eigen::Isometry3d & tf,bool physical=false) {
    const Eigen::Vector3d half=halfExtents(tf.linear());
    if(pipeline_ && table_monitor_ && !table_permitted_)
      require(tf.translation().y()+half.y()<table_center_.y()-table_size_.y()/2-.03,
              "Pipeline object entered the shared area before permission");
    const double z=tf.translation().z()-half.z();
    require(tf.linear()(2,2)>std::cos(physical ? .05236 : .003),"Prism is not upright in table carry");
    for(const auto & box:environment_) {
      Eigen::Vector3d gap;
      for(int i=0;i<3;++i) gap[i]=std::max(std::abs(tf.translation()[i]-box[i])-half[i]-box[i+3]/2,0.);
      require(gap.norm()>=(physical ? .005 : .015),"Prism too close to table/rack during carry");
    }
    if(overTable(tf.translation(),half)) {
      require(z>table_center_.z()+table_size_.z()/2+(physical ? .01 : .03),
        "Prism too low above table during carry");
      if(physical) min_table_bottom_=std::min(min_table_bottom_,z);
    }
  }
  Pose boxTarget(const moveit::core::RobotState & state,const Eigen::Vector3d & target,double yaw=0) {
    require(state.hasAttachedBody(object_id_),"Carry rehearsal lost prism geometry");
    const auto & hand=state.getGlobalLinkTransform(names_.tcp);
    const auto & box=state.getAttachedBody(object_id_)->getGlobalCollisionBodyTransforms().front();
    const Eigen::Quaterniond q=Eigen::Quaterniond(Eigen::AngleAxisd(yaw,Eigen::Vector3d::UnitZ()))*Eigen::Quaterniond(hand.rotation());
    const Eigen::Vector3d p=target-q*(hand.inverse()*box.translation());Pose pose;
    pose.position.x=p.x();pose.position.y=p.y();pose.position.z=p.z();
    pose.orientation.w=q.w();pose.orientation.x=q.x();pose.orientation.y=q.y();pose.orientation.z=q.z();
    return pose;
  }
  void attach(const Scene & s,const moveit::core::RobotState & state,const Pose & p) {
    s->setCurrentState(state);
    auto o=object(p);s->processCollisionObjectMsg(o);
    moveit_msgs::msg::AttachedCollisionObject a;a.link_name=names_.tcp;
    a.touch_links={names_.left_finger,names_.right_finger};a.object.id=object_id_;
    a.object.operation=a.object.ADD;
    require(s->processAttachedCollisionObjectMsg(a),"Prism preflight attachment failed");
    require(s->getCurrentState().hasAttachedBody(object_id_),"Prism preflight lost attached geometry");
  }
  robot_trajectory::RobotTrajectory path(const Scene & s,const Pose & end,double scale,
    bool execution=false,HeldPath kind=HeldPath::vertical_lift,double * minimum_margin=nullptr,
    bool grasp_entry=false,bool across=false,
    std::vector<moveit::core::RobotStatePtr> * entry_samples=nullptr) {
    prism_test::RouteProfile profile;
    std::vector<moveit::core::RobotStatePtr> points;
    if(!motion_.checkedFinePath(*s,s->getCurrentState(),end,points,prism_test::limits::kFinePathJointMargin,true)) {
      require(null_space_fallback_,"Prism collision-checked fine path rejected");
      // Same line, same per-point checks against the same scene; only the
      // spare (7th) degree of freedom is used to keep joints off their limits.
      Eigen::Isometry3d target=Eigen::Isometry3d::Identity();
      target.translation()=fc::point(end);target.linear()=fc::rotation(end).toRotationMatrix();
      const auto & current=s->getCurrentState();
      const auto result=prism_test::null_space::finePath(*s,current,current.getJointModelGroup(names_.group),
        current.getLinkModel(names_.tcp),target,prism_test::limits::kFinePathJointMargin,points);
      if(!result.ok) {
        RCLCPP_WARN(n_->get_logger(),"NULL-SPACE FALLBACK FAILED: stopped at %.1f%% of the line: %s",100.*result.done,result.reason.c_str());
        throw std::runtime_error("Prism collision-checked fine path rejected");
      }
      RCLCPP_INFO(n_->get_logger(),"NULL-SPACE FALLBACK: straight path completed, %zu points, min joint margin %.3f rad, push active on %d steps",
        points.size(),result.min_margin,result.pushed_steps);
    }
    profile.fine=prism_test::RouteProfile::Clock::now();
    // The shelf link contains the supporting board as well as the rack. While
    // tolerating that initial touching pair, separately bound the complete prism
    // inside its original unobstructed vertical column and below the next board.
    const auto validate=[this,&s,kind,minimum_margin](const moveit::core::RobotState & state) {
      const auto * joints=state.getJointModelGroup(names_.group);
      const double margin=fc::ArmMotion::jointLimitMargin(state,joints);
      if(minimum_margin) *minimum_margin=std::min(*minimum_margin,margin);
      // Name the failed check: bounds, joint-limit margin or collision.
      if(!state.satisfiesBounds(joints) || margin<prism_test::limits::kFinePathJointMargin)
        throw std::runtime_error("Prism path state invalid after timing: joint margin "+std::to_string(margin)+
          " rad (required 0.05)"+(state.satisfiesBounds(joints) ? "" : ", outside joint bounds"));
      if(s->isStateColliding(state,names_.group))
        throw std::runtime_error("Prism path state invalid after timing: collision");
      if(!state.hasAttachedBody(object_id_)) return;
      const auto * body=state.getAttachedBody(object_id_);
      const auto & tf=body->getGlobalCollisionBodyTransforms().front();
      if(kind==HeldPath::table_carry || kind==HeldPath::table_alignment) {carryGeometry(tf);return;}
      if(kind==HeldPath::table_seat) {
        const Eigen::Vector3d delta=tf.translation()-place_center_;
        const double extent=halfExtents(tf.linear()).z();
        require(delta.head<2>().norm()<.003 && tf.translation().z()-extent>=place_surface_-.0003 &&
          delta.z()<.0205 && tf.linear()(2,2)>std::cos(.00873),"Prism left bounded pedestal seating corridor");
        return;
      }
      const double half_z=halfExtents(tf.linear()).z();
      require(tf.translation().z()-half_z>=support_-.0003 &&
        tf.translation().z()+half_z<support_+.14,"Planned prism left source-cell height clearance");
      const Eigen::Vector3d delta=tf.translation()-fc::point(initial_);
      if(kind==HeldPath::vertical_lift) {
        require(delta.head<2>().norm()<.001,"Planned prism left the source-cell vertical clearance");
      } else {
        require(std::abs(delta.x())<.001 && delta.y()>-.001 && delta.y()<.121 &&
          std::abs(delta.z()-.04)<.001,"Planned prism left the raised shelf-exit corridor");
      }
    };
    for(const auto & state:points) validate(*state);
    for(const auto & state:points) sigma_watch_.observe(*state,names_.group,names_.tcp);
    profile.validated=prism_test::RouteProfile::Clock::now();
    double raw_margin=std::numeric_limits<double>::infinity();
    if(prism_test::rehearsalOnly())
      for(const auto & p:points)
        raw_margin=std::min(raw_margin,fc::ArmMotion::jointLimitMargin(*p,p->getJointModelGroup(names_.group)));
    if(prism_test::rehearsalOnly() && raw_margin>=prism_test::kRehearsalMarginReserve) {
      // Rehearsal: every fine-path state is already validated above and stays
      // clear of the joint-limit margin. The result is never executed or reused.
      require(!execution && !entry_samples,"An executable or previewed path cannot be a rehearsal");
      robot_trajectory::RobotTrajectory checked(motion_.group().getRobotModel(),names_.group);
      for(const auto & p:points) checked.addSuffixWayPoint(*p,0.);
      const auto & endpoint=checked.getLastWayPoint().getGlobalLinkTransform(names_.tcp);
      require((endpoint.translation()-fc::point(end)).norm()<.00005 &&
        Eigen::Quaterniond(endpoint.rotation()).angularDistance(fc::rotation(end))<.003,
        "Rehearsed prism endpoint diverged");
      return checked;
    }
    robot_trajectory::RobotTrajectory t(motion_.group().getRobotModel(),names_.group);
    robot_trajectory::RobotTrajectory raw(motion_.group().getRobotModel(),names_.group);
    // Raw points stay local and read-only. Timing always modifies independent states.
    if(compact_routes_) {
      for(const auto & p:points) raw.addSuffixWayPoint(p,0);
    } else {
      for(const auto & p:points) t.addSuffixWayPoint(*p,0);
      raw=robot_trajectory::RobotTrajectory(t,true);
    }
    profile.prepared=prism_test::RouteProfile::Clock::now();
    const bool forced=execution && n_->get_parameter("force_timing_fallback").as_bool();
    const Eigen::Vector3d start=raw.getFirstWayPoint().getGlobalLinkTransform(names_.tcp).translation();
    const Eigen::Vector3d direction=fc::point(end)-start;
    const Eigen::Quaterniond orientation(raw.getFirstWayPoint().getGlobalLinkTransform(names_.tcp).rotation());
    const auto validate_all=[&](robot_trajectory::RobotTrajectory & timed) {
      for(size_t i=0;i<timed.getWayPointCount();++i) validate(timed.getWayPoint(i));
    };
    const auto finish=[&](robot_trajectory::RobotTrajectory & timed) {
      for(size_t i=0;i<timed.getWayPointCount();++i) validate(timed.getWayPoint(i));
      const auto & endpoint=timed.getLastWayPoint().getGlobalLinkTransform(names_.tcp);
      require((endpoint.translation()-fc::point(end)).norm()<.00005 &&
        Eigen::Quaterniond(endpoint.rotation()).angularDistance(fc::rotation(end))<.003,
        "Timed prism endpoint diverged");
      if(kind==HeldPath::table_carry || kind==HeldPath::table_alignment) {
        moveit_msgs::msg::RobotTrajectory msg;timed.getRobotTrajectoryMsg(msg);
        // Alignment always retains the fine TCP limits, independently of joint scaling.
        carry_limits_.apply(motion_,msg,kind==HeldPath::table_carry && scale>.03,"PRISM TABLE CARRY");
        timed.setRobotTrajectoryMsg(raw.getFirstWayPoint(),msg);
      }
    };
    bool reduced=false;
    const bool alignment=reduce_alignment_timing_ && kind==HeldPath::table_alignment &&
      direction.norm()>.01 && raw.getWayPointCount()>=512;
    const double angle=orientation.angularDistance(fc::rotation(end));
    const bool straight=reduce_table_timing_points_ && kind==HeldPath::table_carry &&
      prism_test::reduceTableTiming(direction.norm(),direction.z(),angle,across && adaptive_across_timing_);
    // Object-limited timing (executed held transit paths only): the same reduced
    // waypoints and the same per-sample corridor and scene checks as below, but
    // the joint scales come from the object's own speed/acceleration limits.
    const bool object_held=object_timing_ && execution && !forced &&
      (kind==HeldPath::shelf_exit || kind==HeldPath::table_carry || kind==HeldPath::table_alignment) &&
      direction.norm()>.01 && raw.getWayPointCount()>=64 && raw.getFirstWayPoint().hasAttachedBody(object_id_);
    if(!forced && (straight || alignment || object_held)) {
      const char * label=kind==HeldPath::table_alignment ? "LEFT ALIGN" : kind==HeldPath::shelf_exit ? "LEFT EXIT" : "LEFT TABLE";
      const auto end_orientation=fc::rotation(end);
      const auto started=Wall::now();
      robot_trajectory::RobotTrajectory candidate(raw.getRobotModel(),names_.group);
      const size_t last=raw.getWayPointCount()-1;
      for(size_t i=0;i<last;i+=8) candidate.addSuffixWayPoint(raw.getWayPoint(i),0);
      candidate.addSuffixWayPoint(raw.getWayPoint(last),0);
      const size_t timing_points=candidate.getWayPointCount();
      try {
        bool object_timed=false;
        if(object_held) {
          const auto & first=candidate.getFirstWayPoint();
          const auto * tcp_link=first.getLinkModel(names_.tcp);
          const Eigen::Vector3d box=first.getGlobalLinkTransform(tcp_link).inverse()*
            first.getAttachedBody(object_id_)->getGlobalCollisionBodyTransforms().front().translation();
          robot_trajectory::RobotTrajectory faster(candidate.getRobotModel(),names_.group);
          const auto r=prism_test::object_timing::retime(candidate,scale,object_limits_,candidate.getGroup(),tcp_link,box,faster);
          if(r.ok) {
            candidate=std::move(faster);object_timed=true;
            RCLCPP_INFO(n_->get_logger(),"OBJECT TIMING: %s %.2f -> %.2f sim s (velocity scale %.3f, acceleration scale %.3f); "
              "object peaks v=%.3f m/s w=%.3f rad/s a=%.3f m/s2 alpha=%.3f rad/s2",label,r.before.duration,r.after.duration,
              r.velocity_scale,r.acceleration_scale,r.after.v,r.after.w,r.after.a,r.after.alpha);
          } else {
            RCLCPP_INFO(n_->get_logger(),"OBJECT TIMING SKIPPED: %s keeps scale %.3f (no faster timing within the object limits)",label,scale);
          }
        }
        if(!object_timed) require(motion_.timeWithRetry(candidate,scale,true),"Timing failed on reduced waypoints");
        const auto & joints=candidate.getGroup()->getVariableNames();
        auto sample=candidate.getFirstWayPoint();
        double previous_ratio=-.001;
        for(size_t i=0;i<candidate.getWayPointCount();++i) {
          const auto & b=candidate.getWayPoint(i);
          const auto & a=i ? candidate.getWayPoint(i-1) : b;
          double change=0;
          for(const auto & joint:joints)
            change=std::max(change,std::abs(a.getVariablePosition(joint)-b.getVariablePosition(joint)));
          require(change<prism_test::limits::kMaxJointStep,"Reduced timing introduced a joint jump");
          const int samples=std::max(1,static_cast<int>(std::ceil(change/.001)));
          for(int j=1;j<=samples;++j) {
            a.interpolate(b,double(j)/samples,sample);sample.update();validate(sample);
            const auto & tcp=sample.getGlobalLinkTransform(names_.tcp);
            const double ratio=(tcp.translation()-start).dot(direction)/direction.squaredNorm();
            // Cartesian interpolation slerps the orientation with the same fraction;
            // for a constant orientation this equals `orientation`.
            const auto expected=(alignment || object_held) ? orientation.slerp(ratio,end_orientation) : orientation;
            require(ratio>=previous_ratio-1e-5 && ratio<=1.001 &&
              (tcp.translation()-start-ratio*direction).norm()<.0001 &&
              Eigen::Quaterniond(tcp.rotation()).angularDistance(expected)<.0015,
              "Reduced timing left the checked Cartesian path");
            previous_ratio=ratio;
          }
        }
        const auto & endpoint=candidate.getLastWayPoint().getGlobalLinkTransform(names_.tcp);
        require((endpoint.translation()-fc::point(end)).norm()<.00005 &&
          Eigen::Quaterniond(endpoint.rotation()).angularDistance(fc::rotation(end))<.003,
          "Reduced timing changed the checked endpoint");
        if(alignment || (across && adaptive_across_timing_)) finish(candidate);
        t=std::move(candidate);reduced=true;
        RCLCPP_INFO(n_->get_logger(),"%s REDUCED TIMING PASSED: execution=%d raw=%zu input=%zu wall=%.3f s",
          label,execution,raw.getWayPointCount(),timing_points,std::chrono::duration<double>(Wall::now()-started).count());
      } catch(const std::exception & error) {
        RCLCPP_INFO(n_->get_logger(),"%s REDUCED TIMING FALLBACK: execution=%d reason=%s",label,execution,error.what());
      }
    }
    if(compact_routes_ && !reduced) {
      const auto before=prism_test::RouteProfile::Clock::now();
      t=robot_trajectory::RobotTrajectory(raw,true);
      profile.prepared+=prism_test::RouteProfile::Clock::now()-before;
    }
    const bool diagnostic=grasp_entry && prism_test::exerciseEntryRecovery();
    if(diagnostic) RCLCPP_WARN(n_->get_logger(),"ENTRY TIMING TEST: simulating timing failure");
    const bool two_speed=grasp_entry && two_speed_entry_.enabled && !forced && !diagnostic && !reduced &&
      prism_test::twoSpeedEntryTiming(motion_,raw,t,two_speed_entry_.fast_scale,scale,two_speed_entry_.slow_distance,
        validate,n_->get_logger());
    if(!reduced && !two_speed && (forced || diagnostic || !motion_.timeWithRetry(t,scale,true)) &&
       (forced || !grasp_entry || !prism_test::recoverEntryTiming(motion_,raw,t,scale,validate,n_->get_logger()))) {
      RCLCPP_WARN(n_->get_logger(),"PRISM TIMING FALLBACK: %s (%s)",
        forced ? "forced diagnostic" : "TOTG retries exhausted",
        kind==HeldPath::table_alignment ? "table alignment" :
        kind==HeldPath::table_carry ? "table carry" : (kind==HeldPath::shelf_exit ? "shelf exit" :
        (raw.getFirstWayPoint().hasAttachedBody(object_id_) ? "lift" : "entry")));
      if(forced || !prism_test::stepDownTiming(motion_,raw,t,scale,validate_all,n_->get_logger(),"left")) {
        t=prism_test::checkedTiming(raw,names_.tcp,scale,validate);
        RCLCPP_INFO(n_->get_logger(),"PRISM FALLBACK CHECKED: %zu points, %.3f sim s",t.getWayPointCount(),t.getDuration());
      }
    }
    if(!(reduced && (alignment || (across && adaptive_across_timing_)))) {
      const double margin_before=minimum_margin ? *minimum_margin : 0.;
      try {finish(t);}
      catch(const std::runtime_error & e) {
        // The fine path itself is valid; only resampled timed states failed.
        // Use the exact-path timing, which validates every interpolated state.
        if(minimum_margin) *minimum_margin=margin_before;
        RCLCPP_WARN(n_->get_logger(),"PRISM TIMING RECHECK: %s; trying lower TOTG scales before exact-path checked timing",e.what());
        bool stepped=prism_test::stepDownTiming(motion_,raw,t,scale,validate_all,n_->get_logger(),"left recheck");
        if(stepped) {
          try {finish(t);}
          catch(const std::runtime_error &) {stepped=false;if(minimum_margin) *minimum_margin=margin_before;}
        }
        if(!stepped) {
          t=prism_test::checkedTiming(raw,names_.tcp,scale,validate);
          finish(t);
          RCLCPP_INFO(n_->get_logger(),"PRISM FALLBACK CHECKED: %zu points, %.3f sim s",t.getWayPointCount(),t.getDuration());
        }
      }
    }
    if(across && execution) {
      const char * mode=forced ? "forced" : !straight ? "full" : !reduced ? "fallback" :
        std::abs(direction.z())<.0001 ? "standard" : "adaptive";
      RCLCPP_INFO(n_->get_logger(),"TABLE CROSS TIMING: adaptive=%d mode=%s dz_mm=%.6f angle_rad=%.8f distance_m=%.6f points=%zu",
        int(adaptive_across_timing_),mode,direction.z()*1000,angle,direction.norm(),raw.getWayPointCount());
    }
    profile.report(n_->get_logger(),points.size(),compact_routes_,reduced);
    if(entry_samples) *entry_samples=std::move(points);
    return t;
  }
  struct EntryPreview {
    std::vector<moveit::core::RobotStatePtr> samples;
    std::optional<moveit_msgs::msg::RobotTrajectory> timed;
  };
  void previewEntry(const fc::Group::Plan & plan,const Pose & pick,EntryPreview & preview) {
    auto predicted=scene();
    const auto & jt=plan.trajectory.joint_trajectory;
    require(!jt.points.empty() && jt.joint_names.size()==7 &&
      jt.points.back().positions.size()==7,"Incomplete approach endpoint");
    auto state=predicted->getCurrentState();
    const auto * group=state.getJointModelGroup(names_.group);
    require(jt.joint_names==group->getVariableNames(),"Unexpected approach joint order");
    state.setJointGroupPositions(group,jt.points.back().positions);
    state.zeroVelocities();state.zeroAccelerations();state.update();
    predicted->setCurrentState(state);
    auto entry=path(predicted,pick,entry_scale_,true,HeldPath::vertical_lift,nullptr,true,false,&preview.samples);
    moveit_msgs::msg::RobotTrajectory msg;
    entry.getRobotTrajectoryMsg(msg);
    preview.timed=std::move(msg);
  }
  robot_trajectory::RobotTrajectory verifyEntry(const Scene & fresh,const Pose & pick,const EntryPreview & preview) {
    const auto & start=fresh->getCurrentState();
    const auto * group=start.getJointModelGroup(names_.group);
    require(!start.hasAttachedBody(object_id_) && fresh->getWorld()->hasObject(object_id_),
            "Source object missing or attached");
    robot_trajectory::RobotTrajectory entry(start.getRobotModel(),names_.group);
    entry.setRobotTrajectoryMsg(start,*preview.timed);
    require(entry.getWayPointCount()>1 && preview.samples.size()>1,"Incomplete entry preview");
    for(const auto & name:group->getVariableNames())
      require(std::abs(start.getVariablePosition(name)-entry.getFirstWayPoint().getVariablePosition(name))<.0001,
              "Measured approach differs from prediction");
    // Preserve current fingers and the other arm. Only replay the left arm joints.
    auto sample=start;
    std::vector<double> joints;
    const auto check=[&](const moveit::core::RobotState & from) {
      from.copyJointGroupPositions(group,joints);
      sample.setJointGroupPositions(group,joints);sample.update();
      require(sample.satisfiesBounds(group) && fc::ArmMotion::jointLimitMargin(sample,group)>=.05 &&
              !fresh->isStateColliding(sample),"Entry preview failed current scene checks");
    };
    check(start);
    auto middle=start;
    start.interpolate(entry.getFirstWayPoint(),.5,middle);check(middle);
    for(const auto & point:preview.samples) check(*point);
    for(size_t i=0;i<entry.getWayPointCount();++i) check(entry.getWayPoint(i));
    const auto & end=sample.getGlobalLinkTransform(names_.tcp);
    require((end.translation()-fc::point(pick)).norm()<.00005 &&
      Eigen::Quaterniond(end.rotation()).angularDistance(fc::rotation(pick))<.003,"Entry preview endpoint changed");
    return entry;
  }
  void monitor() {
    const auto p=tracker_.fresh();const auto tcp=motion_.group().getCurrentPose().pose;
    drift_=std::max(drift_,(fc::rotation(tcp).inverse()*(fc::point(p)-fc::point(tcp))-reference_).norm());
    angle_=std::max(angle_,refq_.angularDistance(fc::rotation(tcp).inverse()*fc::rotation(p)));
    require(drift_<.005 && angle_<.0873,"Prism slipped or rotated in grasp");
    require(!contacts_.unexpected(),"Prism touched a non-finger robot link");
    require(contacts_.fingersFresh(1s),"Prism two-finger contact stale/missing");
    // The source board only bounds the lift and level shelf exit. After
    // clearance the upper rows are higher than the shared transfer path.
    if(!source_cleared_) {
      require(bottom(p)>support_-.0003,"Prism penetrated source board");
    } else {
      const double half_y=halfExtents(fc::rotation(p).toRotationMatrix()).y();
      require(p.position.y-half_y>front_+.005,"Held object returned to source rack");
    }
    if(!carrying_ && bottom(p)>support_+.002) {contacts_.setCarrying(true);carrying_=true;}
    require(!contacts_.carryContact(),"Carried prism touched an obstacle");
    require(!contacts_.robotTouched("TABLE"),"Robot contacted table or pedestal");
    if(seating_monitor_) {
      require(bottom(p)>=place_surface_-.0003 && tilt(p)<.00873 &&
        (fc::point(p)-place_center_).head<2>().norm()<.003,"Physical prism left seating tolerances");
    } else if(table_monitor_) {
      Eigen::Isometry3d tf=Eigen::Isometry3d::Identity();tf.translation()=fc::point(p);
      tf.linear()=fc::rotation(p).toRotationMatrix();carryGeometry(tf,true);
    }
  }
  std::optional<Preplan> preplan(const moveit::core::RobotState & start,const Eigen::Vector3d & center,double scale,
                                 HeldPath kind,double yaw=0) {
    if(!left_preplan_) return std::nullopt;
    try {
      auto s=scene();s->setCurrentState(start);
      Preplan plan;plan.goal=boxTarget(s->getCurrentState(),center,yaw);
      plan.trajectory=std::async(std::launch::async,[this,s,goal=plan.goal,scale,kind]{return path(s,goal,scale,true,kind);});
      return plan;
    } catch(const std::exception & e) {
      RCLCPP_INFO(n_->get_logger(),"LEFT PREPLAN SKIPPED: %s",e.what());
      return std::nullopt;
    }
  }
  std::optional<robot_trajectory::RobotTrajectory> usePreplanned(std::optional<Preplan> & pending,const char * label) {
    if(!pending) return std::nullopt;
    auto plan=std::move(*pending);pending.reset();
    try {
      auto t=plan.trajectory.get();
      const auto current=motion_.group().getCurrentState(3);
      require(bool(current),"Current robot state unavailable");
      double offset=0;
      for(const auto & name:current->getJointModelGroup(names_.group)->getVariableNames())
        offset=std::max(offset,std::abs(current->getVariablePosition(name)-t.getFirstWayPoint().getVariablePosition(name)));
      if(offset<.003) {
        RCLCPP_INFO(n_->get_logger(),"LEFT PREPLAN USED: %s (start offset %.4f rad)",label,offset);
        return t;
      }
      RCLCPP_INFO(n_->get_logger(),"LEFT PREPLAN STALE: %s start offset %.4f rad; planning again",label,offset);
    } catch(const std::exception & e) {
      RCLCPP_INFO(n_->get_logger(),"LEFT PREPLAN REPLAN: %s (%s)",label,e.what());
    }
    return std::nullopt;
  }
  void execute(robot_trajectory::RobotTrajectory & t,bool holding,bool pair=false) {
    const auto current=motion_.group().getCurrentState(3);
    require(bool(current),"Current robot state unavailable");
    const auto *j=current->getJointModelGroup(names_.group);
    for(const auto & name:j->getVariableNames())
      require(std::abs(current->getVariablePosition(name)-t.getFirstWayPoint().getVariablePosition(name))<.01,
        "Prism trajectory start mismatch");
    moveit_msgs::msg::RobotTrajectory msg;t.getRobotTrajectoryMsg(msg);
    prism_test::jacobian::logReport(n_->get_logger(),*current,names_.group,names_.tcp,msg,pair);
    // Zone-lock mode (opt-in): unpaired motions also go to the executor,
    // which drives both arm controllers independently.
    auto result=std::async(std::launch::async,[this,msg,pair]{
      return pair ? paired_.run(motion_.group(),msg) : solo_.enabled() ? solo_.run(motion_.group(),msg) : motion_.group().execute(msg);});
    try {
      const double planned=rclcpp::Duration(msg.joint_trajectory.points.back().time_from_start).seconds();
      // Budget in simulated progress: a slow simulation is not a failed motion.
      prism_test::SimDeadline deadline(n_->get_clock(),std::max(pair ? 310. : 125.,3.*planned+30.));
      while(result.wait_for(100ms)!=std::future_status::ready) {
        deadline.check("Prism execution timeout");
        if(holding) monitor();
        else if(release_monitor_) releasedSample();
      }
      require(result.get()==moveit::core::MoveItErrorCode::SUCCESS,"Prism execution failed");
      if(holding) monitor();
      else if(release_monitor_) releasedSample();
    } catch(...) {if(pair) paired_.cancel();else solo_.cancel();motion_.group().stop();if(result.valid()) result.wait();throw;}
  }
  void hold() {
    const auto start=n_->now();prism_test::SimDeadline clock_guard(n_->get_clock(),30.,30.);
    while((n_->now()-start).seconds()<windows_.hold) {
      require(rclcpp::ok(),"Prism hold interrupted");clock_guard.check("Prism hold simulation clock timeout");
      monitor();std::this_thread::sleep_for(windows_.poll);
    }
  }
  void waitForTablePermit(bool release=false) {
    if(!pause_before_table_) return;
    monitor();const auto held=tracker_.fresh();
    auto latch=std::make_shared<prism::TableGateLatch>();
    const auto gate_name=table_gate_service_+(early_table_ && !release ? "/approach" : "");
    auto service=n_->create_service<std_srvs::srv::Trigger>(gate_name,
      [latch](const std_srvs::srv::Trigger::Request::SharedPtr,
              std_srvs::srv::Trigger::Response::SharedPtr response) {
        response->success=latch->grant();
        response->message=response->success ? "One-shot table permit received" : "Permit already consumed or closed";
      });
    try {
      RCLCPP_INFO(n_->get_logger(),"%s: object=%s gate=%s; continuous grasp monitor active",
        release ? "PRISM LEFT RELEASE READY" : "PRISM LEFT SOURCE READY",object_id_.c_str(),gate_name.c_str());
      // Same rule as the table gate coordinator: the wait ends only after the
      // budget has passed in both wall and simulation time, or the clock stalls.
      prism_test::SimDeadline deadline(n_->get_clock(),static_cast<double>(table_wait_seconds_));
      const bool adaptive=early_table_ && n_->has_parameter("adaptive_gate") &&
                          n_->get_parameter("adaptive_gate").as_bool();
      unsigned samples=0;
      do {
        require(rclcpp::ok(),"Table permit wait interrupted; held prism requires reconciliation");
        deadline.check("Table permit timeout; held prism requires reconciliation");
        monitor();const auto current=tracker_.fresh();
        require((fc::point(current)-fc::point(held)).norm()<.003 && tilt(current)<.00873,
          "Prism moved while waiting for table permit");
        const Eigen::Vector3d half=halfExtents(fc::rotation(current).toRotationMatrix());
        if(release) {
          const Eigen::Vector3d above=place_center_+.02*Eigen::Vector3d::UnitZ();
          require((fc::point(current)-above).norm()<.003,"Waiting prism moved off pedestal approach");
        } else require(!overTable(fc::point(current),half),"Waiting prism entered shared table area");
        ++samples;std::this_thread::sleep_for(adaptive ? windows_.poll : 100ms);
      } while(!latch->granted());
      latch->close();service.reset();
      // The permit permits continuation of this sequential experiment only.
      // The existing carry/placement paths are replanned from the current scene.
      monitor();motion_.checkStartState("PRISM TABLE PERMIT CONTINUATION");
      RCLCPP_INFO(n_->get_logger(),"%s: object=%s monitored_samples=%u",
        release ? "PRISM LEFT RELEASE PERMIT ACCEPTED" : "PRISM LEFT TABLE PERMIT ACCEPTED",object_id_.c_str(),samples);
    } catch(...) {latch->close();service.reset();throw;}
  }
  void probePlacement(const Scene & s,double yaw) {
    Eigen::Vector3d above=place_center_;above.z()+=.02;
    auto align=path(s,boxTarget(s->getCurrentState(),above,yaw),alignment_scale_,false,HeldPath::table_alignment);
    s->setCurrentState(align.getLastWayPoint());
    s->getAllowedCollisionMatrixNonConst().setEntry(object_id_,"table_link",true);
    Eigen::Vector3d pressed=place_center_;pressed.z()-=.0001;
    auto seat=path(s,boxTarget(s->getCurrentState(),pressed),.01,false,HeldPath::table_seat);
    s->setCurrentState(seat.getLastWayPoint());
    const Eigen::Quaterniond resting_q(s->getCurrentState().getAttachedBody(object_id_)->getGlobalCollisionBodyTransforms().front().linear());
    moveit_msgs::msg::AttachedCollisionObject detach;detach.link_name=names_.tcp;
    detach.object.id=object_id_;detach.object.operation=detach.object.REMOVE;
    require(s->processAttachedCollisionObjectMsg(detach),"Could not rehearse prism detachment");
    Pose resting;resting.orientation.w=resting_q.w();resting.orientation.x=resting_q.x();
    resting.orientation.y=resting_q.y();resting.orientation.z=resting_q.z();resting.position.x=place_center_.x();
    resting.position.y=place_center_.y();resting.position.z=place_center_.z();s->processCollisionObjectMsg(object(resting));
    auto open=s->getCurrentState();
    open.setVariablePosition(names_.finger_joint_prefix+"1",.04);open.setVariablePosition(names_.finger_joint_prefix+"2",.04);open.update();
    s->setCurrentState(open);const auto & tf=open.getGlobalLinkTransform(names_.tcp);
    Pose retreat;const Eigen::Quaterniond q(tf.rotation());
    retreat.orientation.w=q.w();retreat.orientation.x=q.x();retreat.orientation.y=q.y();retreat.orientation.z=q.z();
    const Eigen::Vector3d out=tf.translation()-.12*tf.linear().col(2);
    retreat.position.x=out.x();retreat.position.y=out.y();retreat.position.z=out.z();
    auto free_path=path(s,retreat,retreat_scale_);
    RCLCPP_INFO(n_->get_logger(),"PRISM PLACE PREFLIGHT PASSED: yaw=%.0f deg; descent, supported opening and free retreat checked (%zu points)",yaw*180/M_PI,free_path.getWayPointCount());
  }
  bool table_permitted_=false;
  double qualifyTableRoute(const Scene & start, bool check_placement) {
    // Only checked: the executed table paths are planned and timed later.
    prism_test::RehearsalScope rehearsal(geometry_rehearsal_);
    double margin=std::numeric_limits<double>::infinity();
    auto carry=start->diff();
    const auto *body=carry->getCurrentState().getAttachedBody(object_id_);
    require(body && !body->getGlobalCollisionBodyTransforms().empty(),"Table route requires the held prism");
    Eigen::Vector3d raised=body->getGlobalCollisionBodyTransforms().front().translation();
    raised.z()=carry_target_.z();
    size_t rise_points=0;
    if(!staged_ || std::abs(raised.z()-body->getGlobalCollisionBodyTransforms().front().translation().z())>.001) {
      auto rise=path(carry,boxTarget(carry->getCurrentState(),raised),carry_limits_.transitScale(),false,HeldPath::table_carry,&margin);
      rise_points=rise.getWayPointCount();
      carry->setCurrentState(rise.getLastWayPoint());
    }
    if(pipeline_ && !staged_) {
      auto approach=path(carry,boxTarget(carry->getCurrentState(),stop_),carry_limits_.transitScale(),false,HeldPath::table_carry,&margin);
      carry->setCurrentState(approach.getLastWayPoint());
    }
    auto across=path(carry,boxTarget(carry->getCurrentState(),carry_target_),carry_limits_.transitScale(),false,HeldPath::table_carry,&margin,false,/*across=*/true);
    if(check_placement) {
      carry->setCurrentState(across.getLastWayPoint());
      bool qualified=false;
      // Try the successful mixed-queue orientation first, preserving the other candidates' order.
      const auto yaws=cylinder_ ? std::array<double,4>{-M_PI/2,0.,M_PI/2,M_PI} :
        std::array<double,4>{-M_PI/2,M_PI/2,M_PI,0.};
      for(double yaw:yaws) {
        const double sigma_before=sigma_watch_.save();
        try {
          probePlacement(carry->diff(),yaw);
          place_yaw_=yaw;qualified=true;break;
        } catch(const std::exception & error) {
          sigma_watch_.restore(sigma_before);
          RCLCPP_WARN(n_->get_logger(),"PRISM PLACE ORIENTATION rejected: yaw=%.0f deg (%s)",yaw*180/M_PI,error.what());
        }
      }
      require(qualified,"No fully checked level placement orientation");
    }
    RCLCPP_INFO(n_->get_logger(),"PRISM TABLE PREFLIGHT PASSED: raise=%zu across=%zu carry_margin=%.5f rad; exact prism and full collisions",rise_points,across.getWayPointCount(),margin);
    return margin;
  }
  void qualifyDeferredTableRoute() {
    const double nominal_height=carry_target_.z();
    for(double offset:{0.,.04,-.04,.08,-.02}) {
      monitor();
      carry_target_.z()=nominal_height+offset;
      try {
        qualifyTableRoute(scene(),true);
      } catch(const std::exception & error) {
        RCLCPP_WARN(n_->get_logger(),"PRISM TABLE HEIGHT REJECTED: z=%.4f (%s)",carry_target_.z(),error.what());
        continue;
      }
      monitor();
      RCLCPP_INFO(n_->get_logger(),"PRISM DEFERRED TABLE ROUTE QUALIFIED: z=%.4f; fresh scene after permit",carry_target_.z());
      return;
    }
    carry_target_.z()=nominal_height;
    throw std::runtime_error("No checked deferred table route from the held posture");
  }
  // Early park (opt-in): the park actor plans from the planned retreat end
  // while this actor retreats and verifies. Written atomically (rename).
  std::string retreat_joints_file_;
  void shareRetreatJoints(const robot_trajectory::RobotTrajectory & retreat) {
    if(retreat_joints_file_.empty()) return;
    std::vector<double> q;retreat.getLastWayPoint().copyJointGroupPositions(names_.group,q);
    const std::string temporary=retreat_joints_file_+".tmp";
    {
      std::ofstream out(temporary);out<<std::setprecision(17);
      for(double v:q) out<<v<<' ';
      out<<'\n';require(bool(out),"Could not write the shared retreat joints");
    }
    require(std::rename(temporary.c_str(),retreat_joints_file_.c_str())==0,"Could not publish the shared retreat joints");
    RCLCPP_INFO(n_->get_logger(),"EARLY PARK: retreat end joints shared with the park actor");
  }
  void place() {
    auto & g=motion_.group();
    Eigen::Vector3d above=place_center_;above.z()+=.02;
    Pose goal=align_preplan_ ? align_preplan_->goal : Pose{};
    auto preplanned=usePreplanned(align_preplan_,"table alignment");
    Scene s;
    if(!preplanned) {s=scene();goal=boxTarget(s->getCurrentState(),above,place_yaw_);}
    auto align=preplanned ? std::move(*preplanned) : path(s,goal,alignment_scale_,true,HeldPath::table_alignment);
    RCLCPP_INFO(n_->get_logger(),"TABLE ALIGN PLAN: scale=%.3f duration=%.3f sim s",alignment_scale_,align.getDuration());
    execute(align,true,early_table_);motion_.waitAt(&goal,.0005,.003);
    if(early_table_) waitForTablePermit(true);
    const auto p=tracker_.stable();require(tilt(p)<.00873,"Prism not parallel before descent");
    table_monitor_=false;seating_monitor_=true;contacts_.setSeating(true);
    motion_.setBoxCollisions({{"table_link",true}});
    syncAttachment(p,g.getCurrentPose().pose);
    Eigen::Vector3d low=place_center_;low.z()+=.002;
    s=scene();goal=boxTarget(s->getCurrentState(),low);
    auto approach=path(s,goal,.02,true,HeldPath::table_seat);execute(approach,true);motion_.waitAt(&goal,.0002,.0015);
    const double width=dims_.x();
    const auto before_relax=tracker_.fresh();hand_.command(true,width/2-.0002,width);
    const auto relaxed=tracker_.stable();
    require((fc::point(relaxed)-fc::point(before_relax)).norm()<.003 && bottom(relaxed)>=place_surface_-.0003,
      "Prism shifted excessively when reducing squeeze");
    syncAttachment(relaxed,g.getCurrentPose().pose);
    bool seated=false;
    for(int step=0;step<10;++step) {
      const auto current=tracker_.stable();const double gap=bottom(current)-place_surface_;
      require(gap>=-.0003 && tilt(current)<.00873,"Prism seating penetration/tilt too large");
      const bool contact=supported();
      RCLCPP_INFO(n_->get_logger(),"PRISM SEAT step=%d gap=%.4f mm contact=%d",step,gap*1000,contact);
      if(contact && gap<=0) {seated=true;break;}
      const double amount=prism_test::measuredSeatStep(n_,gap,step==0,contact);
      require(gap>-.0001,"No valid support despite bounded pedestal contact depth");
      goal=g.getCurrentPose().pose;goal.position.z-=amount;
      auto seat=path(scene(),goal,.01,true,HeldPath::table_seat);execute(seat,true);motion_.waitAt(&goal,.00015,.0015);
    }
    require(seated,"Prism support not established; gripper stays closed");supportWindow(windows_.support);
    release_reference_=tracker_.fresh();release_monitor_=true;
    RCLCPP_INFO(n_->get_logger(),"PRISM OPEN ON VERIFIED PEDESTAL: two-step opening");
    hand_.command(false,width/2+.001,width);supportWindow(windows_.support);hand_.command(false,.04,width);
    contacts_.setCarrying(false);seating_monitor_=false;
    motion_.detachBox();const auto open_box=tracker_.stable();
    require(motion_.scene().applyCollisionObject(object(open_box)),"Could not restore placed prism to scene");
    supportWindow(windows_.support);
    goal=g.getCurrentPose().pose;const Eigen::Vector3d out=-.12*(fc::rotation(goal)*Eigen::Vector3d::UnitZ());
    goal.position.x+=out.x();goal.position.y+=out.y();goal.position.z+=out.z();
    auto retreat=path(scene(),goal,retreat_scale_,true);
    RCLCPP_INFO(n_->get_logger(),"EMPTY RETREAT PLAN: scale=%.3f duration=%.3f sim s",retreat_scale_,retreat.getDuration());
    shareRetreatJoints(retreat);
    execute(retreat,false);motion_.waitAt(&goal,.001,.003);
    motion_.setBoxCollisions({{names_.left_finger,false},{names_.right_finger,false}});
    motion_.checkStartState("PRISM RELEASED");
    const auto start=n_->now();prism_test::SimDeadline clock_guard(n_->get_clock(),30.,30.);
    Pose final;
    while((n_->now()-start).seconds()<windows_.hold) {
      require(rclcpp::ok(),"Prism post-release interrupted");clock_guard.check("Prism post-release clock timeout");
      releasedSample();final=tracker_.fresh();
      std::this_thread::sleep_for(windows_.poll);
    }
    RCLCPP_INFO(n_->get_logger(),"PRISM TABLE PLACE PASSED: xy_error=%.3f mm release_slip=%.3f mm tilt=%.3f deg bottom_gap=%.4f mm final=(%.5f, %.5f, %.5f); gripper open and withdrawn; inventory unchanged",
      (fc::point(final)-place_center_).head<2>().norm()*1000,release_slip_*1000,release_tilt_*180/M_PI,(bottom(final)-place_surface_)*1000,
      final.position.x,final.position.y,final.position.z);
  }
public:
  explicit Test(rclcpp::Node::SharedPtr n):n_(n),tracker_(n,.04,.05),
    contacts_(n,names_,placementPolicy()),motion_(n,names_,fc::MotionProfile{}),hand_(n) {
    const auto e=n->get_parameter("source_center").as_double_array();
    require(e.size()==3,"Invalid prism source center");expected_={e[0],e[1],e[2]};
    support_=n->get_parameter("support_z").as_double();
    front_=n->get_parameter("source_front_y").as_double();
    stage_=n->get_parameter("stage").as_string();
    if(!n->has_parameter("reduce_table_timing_points")) n->declare_parameter("reduce_table_timing_points",false);
    reduce_table_timing_points_=n->get_parameter("reduce_table_timing_points").as_bool();
    adaptive_across_timing_=n->has_parameter("adaptive_across_timing") &&
      n->get_parameter("adaptive_across_timing").as_bool();
    reduce_alignment_timing_=n->has_parameter("reduce_alignment_timing") &&
      n->get_parameter("reduce_alignment_timing").as_bool();
    if(!n->has_parameter("pause_before_table")) n->declare_parameter("pause_before_table",false);
    if(!n->has_parameter("defer_table_plan")) n->declare_parameter("defer_table_plan",false);
    if(!n->has_parameter("table_wait_seconds")) n->declare_parameter("table_wait_seconds",60);
    if(!n->has_parameter("table_gate_service")) n->declare_parameter("table_gate_service",std::string(""));
    pause_before_table_=n->get_parameter("pause_before_table").as_bool();
    defer_table_plan_=n->get_parameter("defer_table_plan").as_bool();
    const auto table_wait=n->get_parameter("table_wait_seconds").as_int();
    require(table_wait>=1 && table_wait<=600,"Invalid table wait duration");
    table_wait_seconds_=static_cast<int>(table_wait);
    require(!defer_table_plan_ || pause_before_table_,"Deferred table planning requires the coordinator gate");
    table_gate_service_=n->get_parameter("table_gate_service").as_string();
    if(n->has_parameter("retreat_joints_file")) retreat_joints_file_=n->get_parameter("retreat_joints_file").as_string();
    require(!pause_before_table_ || (stage_=="table_place" && table_gate_service_.rfind("/prism_queue/session_",0)==0),
      "Staged left mode requires table_place and a session-scoped gate service");
    require(stage_=="pick" || stage_=="retreat" || stage_=="table_hold" || stage_=="table_place","Invalid prism test stage");
    const auto vector=[&](const char * name) {
      const auto a=n->get_parameter(name).as_double_array();require(a.size()==3,"Invalid carry geometry vector");
      return Eigen::Vector3d(a[0],a[1],a[2]);
    };
    table_center_=vector("carry_table_center");table_size_=vector("carry_table_size");carry_target_=vector("carry_target");
    pipeline_=n->has_parameter("pipeline_stop");
    early_table_=n->has_parameter("early_table") && n->get_parameter("early_table").as_bool();
    require(!early_table_ || pipeline_,"Early table approach requires a staging point");
    if(pipeline_) {
      stop_=vector("pipeline_stop");
      require(paired_.enabled() && defer_table_plan_ && stop_.allFinite() &&
              stop_.y()<table_center_.y()-table_size_.y()/2-.13 &&
              std::abs(stop_.z()-carry_target_.z())<1e-6,"Invalid pipeline waiting point");
    }
    place_center_=vector("place_center");place_size_=vector("place_support_size");place_surface_=n->get_parameter("place_surface").as_double();
    const auto boxes=n->get_parameter("carry_environment_boxes").as_double_array();
    require(!boxes.empty() && boxes.size()%6==0,"Invalid carry environment boxes");
    for(size_t i=0;i<boxes.size();i+=6) environment_.push_back({boxes[i],boxes[i+1],boxes[i+2],boxes[i+3],boxes[i+4],boxes[i+5]});
    if(!n->has_parameter("object_shape")) n->declare_parameter("object_shape",std::string("cuboid"));
    const auto shape=n->get_parameter("object_shape").as_string();
    cylinder_=shape=="cylinder";
    const auto dims=n->get_parameter("object_dimensions").as_double_array();
    require(prism_test::isSupportedBox(shape,dims) ||
      (cylinder_ && dims==std::vector<double>({.04,.04,.06})),
      "Unsupported object shape, dimensions or test stage");
    dims_=Eigen::Vector3d(dims[0],dims[1],dims[2]);
    contacts_.setGazeboZOffset(.05);
    contacts_.addSurface("TABLE","/placement/table_contacts","table_top_collision_pedestal",true);
  }
  prism_test::VerificationWindows windows_;
  prism_test::CarryLimits carry_limits_;
  void run() {
    windows_.configure(n_);
    RCLCPP_INFO(n_->get_logger(),"PRISM OBJECT BINDING: id=%s pose=%s contacts=%s",binding_.id.c_str(),binding_.pose_topic.c_str(),binding_.contact_topic.c_str());
    RCLCPP_INFO(n_->get_logger(),
      "OBJECT PICK BASE: %s; %s %.0fx%.0fx%.0f mm; friction grasp, no weld",
      FR3_CORE_REVISION,cylinder_ ? "CYLINDER" : "BOX",dims_.x()*1000,dims_.y()*1000,dims_.z()*1000);
    RCLCPP_INFO(n_->get_logger(),"PRISM STAGE: %s",stage_.c_str());
    require(fc::waitForControllers(n_,{"arm_1_controller","left_gripper_controller","left_gripper_finger2_controller"},90s),
      "Controllers unavailable");
    motion_.connect();auto & g=motion_.group();g.setEndEffectorLink(names_.tcp);g.setPoseReferenceFrame("world");
    entry_scale_=prism_test::graspEntryScale(n_);
    lift_scale_=prism_test::pickLiftScale(n_);
    two_speed_entry_=prism_test::twoSpeedEntry(n_);
    geometry_rehearsal_=prism_test::geometryRehearsal(n_);
    if(!n_->has_parameter("null_space_fallback")) n_->declare_parameter("null_space_fallback",false);
    null_space_fallback_=n_->get_parameter("null_space_fallback").as_bool();
    left_preplan_=n_->has_parameter("left_preplan") && n_->get_parameter("left_preplan").as_bool();
    if(left_preplan_) RCLCPP_INFO(n_->get_logger(),"LEFT PREPLAN ENABLED: the next held leg is planned during the current one");
    if(null_space_fallback_) RCLCPP_INFO(n_->get_logger(),"NULL-SPACE FALLBACK ENABLED: a stopped straight path is retried with null-space redundancy resolution");
    if(!n_->has_parameter("object_limited_timing")) n_->declare_parameter("object_limited_timing",false);
    if(!n_->has_parameter("object_accel_limit")) n_->declare_parameter("object_accel_limit",.10);
    if(!n_->has_parameter("object_angular_accel_limit")) n_->declare_parameter("object_angular_accel_limit",.30);
    object_timing_=n_->get_parameter("object_limited_timing").as_bool();
    object_limits_.a=n_->get_parameter("object_accel_limit").as_double();
    object_limits_.alpha=n_->get_parameter("object_angular_accel_limit").as_double();
    require(object_limits_.a>0 && object_limits_.a<=.30 && object_limits_.alpha>0 && object_limits_.alpha<=1.,
      "Invalid object acceleration limits");
    if(prism_test::realSpeed(n_)) {
      namespace L=prism_test::limits;
      object_limits_={L::kRealCarryLinear,L::kRealCarryAngular,L::kRealObjectAccel,L::kRealObjectAngularAccel};
    }
    if(object_timing_) RCLCPP_INFO(n_->get_logger(),"LEFT OBJECT LIMITED TIMING ENABLED: shelf exit, table carry and table alignment; "
      "object v<=%.2f m/s w<=%.2f rad/s a<=%.2f m/s2 alpha<=%.2f rad/s2",object_limits_.v,object_limits_.w,object_limits_.a,object_limits_.alpha);
    compact_routes_=n_->has_parameter("compact_route_buffers") && n_->get_parameter("compact_route_buffers").as_bool();
    min_sigma_=prism_test::jacobian::minSigmaParameter(n_);
    if(n_->has_parameter("faster_empty_retreat") && n_->get_parameter("faster_empty_retreat").as_bool())
      retreat_scale_=.06;
    if(n_->has_parameter("faster_shelf_exit") && n_->get_parameter("faster_shelf_exit").as_bool())
      shelf_exit_scale_=.04;
    carry_limits_.configure(n_);
    if(n_->has_parameter("faster_table_align") && n_->get_parameter("faster_table_align").as_bool())
      alignment_scale_=.045;
    if(n_->has_parameter("table_align_060") && n_->get_parameter("table_align_060").as_bool()) {
      require(alignment_scale_==.03,"Select only one table alignment scale");
      alignment_scale_=.060;
    }
    if(n_->has_parameter("table_align_080") && n_->get_parameter("table_align_080").as_bool()) {
      require(alignment_scale_==.03,"Select only one table alignment scale");
      alignment_scale_=.080;
    }
    motion_.setCarryLinearLimit(.10);
    g.setPlanningTime(10);g.setNumPlanningAttempts(3);
    prism_test::configureFreeMotion(n_,motion_);
    require(g.startStateMonitor(15),"State monitor unavailable");
    initial_=tracker_.stable();
    require((fc::point(initial_)-expected_).norm()<.003 && std::abs(bottom(initial_)-support_)<.0005,
      "Prism not resting at expected cell");
    require(fc::rotation(initial_).angularDistance(Eigen::Quaterniond::Identity())<.01,"Initial prism rotated");
    require(motion_.scene().applyCollisionObject(object(initial_)),"Cannot add exact prism to planning scene");
    // A rack is a fixed robot link in this model. Resting on its board is an
    // intentional object/support contact, not an arm collision. Qualify its
    // measured gap above and bound the attached object's vertical column below.
    // All arm/rack and hand/object collision checks remain enabled.
    motion_.setBoxCollisions({{names_.left_finger,true},{names_.right_finger,true},
      {names_.hand,false},{"shelf_1_link",true}});
    hand_.command(false,-1,dims_.x());motion_.checkStartState("PRISM START");
    if(paired_.enabled() && n_->has_parameter("plan_during_left_park") && n_->get_parameter("plan_during_left_park").as_bool()) {
      park_sub_=n_->create_subscription<sensor_msgs::msg::JointState>("/joint_states",rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::JointState::ConstSharedPtr message) {
          std::array<double,7> q{},velocity{};
          for(size_t i=0;i<7;++i) {
            const auto it=std::find(message->name.begin(),message->name.end(),"left_fr3v2_joint"+std::to_string(i+1));
            if(it==message->name.end()) return;
            const size_t k=std::distance(message->name.begin(),it);
            if(k>=message->position.size() || k>=message->velocity.size()) return;
            q[i]=message->position[k];velocity[i]=message->velocity[k];
          }
          const int64_t stamp=int64_t(message->header.stamp.sec)*1000000000+message->header.stamp.nanosec;
          std::lock_guard<std::mutex> lock(park_mutex_);
          park_evidence_.observe(q,velocity,stamp,std::chrono::duration<double>(Wall::now().time_since_epoch()).count());
        });
      const auto & ready=prism::LeftParkEvidence::target;
      std::vector<double> assumed(ready.begin(),ready.end());
      if(n_->has_parameter("left_park_target")) {
        // Direct transit: the park ends at this task's recorded pregrasp
        // (ready stays the fallback, so both poses are accepted).
        const auto target=n_->get_parameter("left_park_target").as_double_array();
        require(target.size()==7,"Invalid left park target");
        std::array<double,7> other{};std::copy(target.begin(),target.end(),other.begin());
        {std::lock_guard<std::mutex> lock(park_mutex_);park_evidence_.acceptAlso(other);}
        assumed=target;
      }
      motion_.assumeJoints(names_.group,assumed);
      RCLCPP_INFO(n_->get_logger(),"LEFT PARK OVERLAP: planning while the left arm parks; snapshots assume %s until the park is verified",
        n_->has_parameter("left_park_target") ? "the recorded pregrasp (direct transit)" : "ready");
    }
    if(!paired_.enabled()) {
      g.setJointValueTarget(std::vector<double>{0,-.785,0,-2.356,0,1.571,.785});
      motion_.executePlan(fc::PlanOptions{},nullptr);motion_.waitAt(nullptr);
    }
    Pose pick=initial_;const auto q=fc::handFrame(-Eigen::Vector3d::UnitY(),Eigen::Vector3d::UnitX());
    pick.orientation.w=q.w();pick.orientation.x=q.x();pick.orientation.y=q.y();pick.orientation.z=q.z();
    Pose pre=pick;pre.position.y+=.12;
    std::vector<double> chosen;double change=0;
    bool found=false;
    bool placement_qualified=false;
    const bool rank_carry=paired_.enabled() && defer_table_plan_ && stage_=="table_place";
    std::vector<std::vector<double>> qualified;
    std::vector<double> best_posture;
    double best_margin=-1.,best_yaw=0.,best_sigma=0.;
    // Best fully rehearsed posture that comes closer to a singularity than
    // min_sigma_. Used only when no better-conditioned posture qualifies.
    struct Fallback {std::vector<double> posture;double retreat=0.,yaw=0.,margin=-1.,sigma=-1.;} low_sigma;
    for(double retreat:{.12,.08,.06}) {
    pre.position.y=pick.position.y+retreat;
    const auto rehearse =
      [&](const Scene & base,const moveit::core::RobotState & st) {
        // A small measured grasp offset can invalidate a near-limit nominal carry.
        // Compare distinct, fully rehearsed postures before committing to a pickup.
        std::vector<double> posture;
        if(rank_carry) {
          // Three candidates normally suffice. When none of them keeps 0.08 rad
          // from the joint limits, look at up to six before accepting a weak one:
          // a near-limit posture can force a much slower checked entry timing.
          const size_t limit=best_margin>=prism_test::limits::kWeakCarryMargin ? prism_test::limits::kNormalCandidates : prism_test::limits::kWeakCandidates;
          if(qualified.size()>=limit || best_margin>=prism_test::limits::kGoodCarryMargin) return false;
          st.copyJointGroupPositions(names_.group,posture);
          for(const auto & prior:qualified)
            if(std::equal(prior.begin(),prior.end(),posture.begin(),posture.end(),
                [](double a,double b){return std::abs(a-b)<.02;})) return false;
        } else if(stage_=="table_place" && placement_qualified) return false;
        if(posture.empty()) st.copyJointGroupPositions(names_.group,posture);
        sigma_watch_.reset();
        prism_test::RehearsalScope rehearsal(geometry_rehearsal_);
        try {
          auto s=rank_carry ? base->diff() : base;
          s->setCurrentState(st);auto entry=path(s,pick,entry_scale_);
          auto held=s->diff();auto closed=entry.getLastWayPoint();
          closed.setVariablePosition(names_.finger_joint_prefix+"1",dims_.x()/2.);
          closed.setVariablePosition(names_.finger_joint_prefix+"2",dims_.x()/2.);closed.update();
          attach(held,closed,initial_);Pose up=pick;up.position.z+=.04;
          // Only the initial resting contact is tolerated; geometry remains above board.
          held->getAllowedCollisionMatrixNonConst().setEntry(object_id_,"shelf_1_link",true);
          auto lift=path(held,up,lift_scale_);
          if(stage_!="pick") {
            auto exit_scene=held->diff();exit_scene->setCurrentState(lift.getLastWayPoint());
            exit_scene->getAllowedCollisionMatrixNonConst().setEntry(object_id_,"shelf_1_link",false);
            Pose out=up;out.position.y+=.12;
            auto exit=path(exit_scene,out,shelf_exit_scale_,false,HeldPath::shelf_exit);
            if(!defer_table_plan_ && (stage_=="table_hold" || stage_=="table_place")) {
              exit_scene->setCurrentState(exit.getLastWayPoint());
              qualifyTableRoute(exit_scene,stage_=="table_place");
            } else if(paired_.enabled()) {
              // Only the private forecast assumes the previous handoff succeeded.
              // After the table gate, plan again with the measured scene.
              auto forecast=exit_scene->diff();
              forecast->setCurrentState(exit.getLastWayPoint());
              const auto prior=n_->get_parameter("previous_object").as_string();
              const auto target=n_->get_parameter("previous_destination").as_double_array();
              require(prior!=object_id_ && target.size()==3 && forecast->getWorld()->hasObject(prior),
                      "Missing previous object for paired pickup forecast");
              Eigen::Isometry3d destination=Eigen::Isometry3d::Identity();
              destination.translation()=Eigen::Vector3d(target[0],target[1],target[2]);
              require(forecast->getWorldNonConst()->setObjectPose(prior,destination),
                      "Cannot forecast the previous shelf placement");
              forecast->getAllowedCollisionMatrixNonConst().setEntry(prior,"shelf_2_link",true);
              const double margin=qualifyTableRoute(forecast,true);
              if(rank_carry) {
                qualified.push_back(posture);
                const double sigma=sigma_watch_.min();
                const bool conditioned=sigma>=min_sigma_;
                RCLCPP_INFO(n_->get_logger(),"JACOBIAN POSTURE: candidate=%zu min_sigma=%.4f carry_margin=%.5f rad %s",
                  qualified.size(),sigma,margin,conditioned ? "accepted" : "low (kept only as fallback)");
                if(conditioned && margin>best_margin) {
                  best_posture=posture;best_margin=margin;best_yaw=place_yaw_;best_sigma=sigma;
                } else if(!conditioned && sigma>low_sigma.sigma) {
                  low_sigma={posture,retreat,place_yaw_,margin,sigma};
                }
              }
            }
            RCLCPP_INFO(n_->get_logger(),"PRISM EXIT PREFLIGHT PASSED: %zu points; full rack collisions enabled",exit.getWayPointCount());
          }
          if(!rank_carry && stage_!="pick") {
            const double sigma=sigma_watch_.min();
            if(sigma<min_sigma_) {
              RCLCPP_WARN(n_->get_logger(),"JACOBIAN POSTURE: min_sigma=%.4f below %.3f; trying a better-conditioned posture",sigma,min_sigma_);
              if(sigma>low_sigma.sigma) low_sigma={posture,retreat,place_yaw_,-1.,sigma};
              return false;
            }
            RCLCPP_INFO(n_->get_logger(),"JACOBIAN POSTURE: min_sigma=%.4f accepted",sigma);
          }
          RCLCPP_INFO(n_->get_logger(),"PRISM PREFLIGHT PASSED: entry=%zu lift=%zu",entry.getWayPointCount(),lift.getWayPointCount());
          if(stage_=="table_place") placement_qualified=true;
          return true;
        } catch(const std::exception & e) {
          RCLCPP_WARN(n_->get_logger(),"PRISM PREFLIGHT rejected: %s",e.what());return false;
        }
      };
    if(rank_carry && retreat==.12 && n_->has_parameter("pregrasp_seed")) {
      const auto seed=n_->get_parameter("pregrasp_seed").as_double_array();
      auto base=std::make_shared<planning_scene::PlanningScene>(g.getRobotModel());
      require(base->setPlanningSceneMsg(motion_.sceneSnapshot()),"Seed scene import failed");
      auto st=base->getCurrentState();
      const auto * group=st.getJointModelGroup(names_.group);
      if(seed.size()==group->getVariableCount() &&
         std::all_of(seed.begin(),seed.end(),[](double v){return std::isfinite(v);})) {
        st.setJointGroupPositions(group,seed);
        st.update();
        Eigen::Isometry3d target=Eigen::Isometry3d::Identity();
        target.translation()=fc::point(pre);
        target.linear()=fc::rotation(pre).toRotationMatrix();
        if(st.satisfiesBounds(group) && st.setFromIK(group,target,names_.tcp,.05)) {
          st.update();
          if(st.satisfiesBounds(group) && fc::ArmMotion::jointLimitMargin(st,group)>=prism_test::limits::kCandidateJointMargin &&
             !base->isStateColliding(st) && rehearse(base,st) && best_margin>=prism_test::limits::kGoodCarryMargin) {
            RCLCPP_INFO(n_->get_logger(),"PREGRASP SEED ACCEPTED: carry_margin=%.5f",best_margin);
            found=true;
            break;
          }
        }
      }
      // A rejected hint must not consume a candidate in the normal search.
      qualified.clear();best_posture.clear();best_margin=-1.;best_yaw=0.;best_sigma=0.;low_sigma=Fallback{};
      placement_qualified=false;place_yaw_=0.;
      RCLCPP_INFO(n_->get_logger(),"PREGRASP SEED REJECTED: running normal search");
    }
    if(rank_carry) {
      // Rank the IK postures before the expensive rehearsals (~10 s each).
      // The pre-score is cheap: sigma_min and joint margin at the pregrasp,
      // grasp, lifted and exited poses, solved by IK seeded from the candidate
      // so it follows the same branch as the straight paths. Postures below
      // min_sigma_ go last; the rest by margin, ties by the smallest
      // reconfiguration. The full rehearsal still decides every candidate.
      const auto postures=motion_.validIks(pre,prism_test::limits::kCandidateJointMargin,"PRISM PREFLIGHT");
      auto base=std::make_shared<planning_scene::PlanningScene>(g.getRobotModel());
      require(base->setPlanningSceneMsg(motion_.sceneSnapshot()),"Ranking scene import failed");
      std::vector<prism_test::posture_rank::Ranked> ranked;
      Pose up=pick;up.position.z+=.04;Pose out=up;out.position.y+=.12;
      std::vector<Eigen::Isometry3d> keys;
      for(const Pose * key:{&pick,&up,&out}) {
        Eigen::Isometry3d target=Eigen::Isometry3d::Identity();
        target.translation()=fc::point(*key);target.linear()=fc::rotation(*key).toRotationMatrix();
        keys.push_back(target);
      }
      for(const auto & posture:postures) {
        auto st=base->getCurrentState();
        const auto * group=st.getJointModelGroup(names_.group);
        st.setJointGroupPositions(group,posture.joints);st.update();
        ranked.push_back(prism_test::posture_rank::score(st,group,names_.tcp,keys,posture.change));
      }
      prism_test::posture_rank::sort(ranked,min_sigma_);
      for(size_t i=0;i<ranked.size();++i)
        RCLCPP_INFO(n_->get_logger(),"CANDIDATE RANK: %zu/%zu key_sigma=%.4f key_margin=%.4f rad change=%.2f rad",
          i+1,ranked.size(),ranked[i].sigma,ranked[i].margin,ranked[i].change);
      found=false;
      size_t rehearsed=0;
      for(const auto & candidate:ranked) {
        if(qualified.size()>=(best_margin>=prism_test::limits::kWeakCarryMargin ? prism_test::limits::kNormalCandidates : prism_test::limits::kWeakCandidates) || best_margin>=prism_test::limits::kGoodCarryMargin) break;
        ++rehearsed;
        if(rehearse(base,candidate.state)) found=true;
      }
      RCLCPP_INFO(n_->get_logger(),"CANDIDATE RANK: rehearsed %zu of %zu, best carry_margin=%.5f",rehearsed,ranked.size(),best_margin);
      // Ranked candidates exhausted: the original sampling search (up to 24 seeds).
      if(!found && best_posture.empty())
        found=motion_.closestIk(pre,prism_test::limits::kCandidateJointMargin,chosen,change,"PRISM PREFLIGHT",rehearse);
    } else found=motion_.closestIk(pre,prism_test::limits::kCandidateJointMargin,chosen,change,"PRISM PREFLIGHT",rehearse);
    if(found) break;
    auto diagnostic=scene();auto st=diagnostic->getCurrentState();
    const auto * j=st.getJointModelGroup(names_.group);
    Eigen::Isometry3d target=Eigen::Isometry3d::Identity();target.translation()=fc::point(pre);
    target.linear()=fc::rotation(pre).toRotationMatrix();
    if(st.setFromIK(j,target,names_.tcp,.1)) {
      st.update();collision_detection::CollisionRequest req;req.contacts=true;req.max_contacts=20;
      collision_detection::CollisionResult res;diagnostic->checkCollision(req,res,st);
      for(const auto & pair:res.contacts) RCLCPP_WARN(n_->get_logger(),"PRISM IK collision: %s / %s",
        pair.first.first.c_str(),pair.first.second.c_str());
    }
    }
    if(!low_sigma.posture.empty() && ((rank_carry && best_posture.empty()) || (!rank_carry && !found))) {
      // Every qualified posture came close to a singularity: keep the best of
      // them rather than failing the task, exactly as before this check.
      RCLCPP_WARN(n_->get_logger(),"JACOBIAN POSTURE FALLBACK: no posture reaches min_sigma=%.3f; using min_sigma=%.4f",
        min_sigma_,low_sigma.sigma);
      pre.position.y=pick.position.y+low_sigma.retreat;
      if(rank_carry) {best_posture=low_sigma.posture;best_margin=low_sigma.margin;best_yaw=low_sigma.yaw;best_sigma=low_sigma.sigma;}
      else {chosen=low_sigma.posture;place_yaw_=low_sigma.yaw;found=true;}
    }
    require(found,"No prism pregrasp with checked entry and lift found");
    if(rank_carry) {
      require(!best_posture.empty(),"Missing checked paired carry posture");
      chosen=best_posture;place_yaw_=best_yaw;
      if(pre.position.y==pick.position.y+.12 && best_margin>=prism_test::limits::kGoodCarryMargin && chosen.size()==7) {
        std::ostringstream joints;
        joints<<std::setprecision(17);
        for(double value:chosen) joints<<' '<<value;
        RCLCPP_INFO(n_->get_logger(),"PREGRASP SEED CANDIDATE:%s",joints.str().c_str());
      }
      RCLCPP_INFO(n_->get_logger(),"PAIRED CARRY SELECTED: qualified=%zu carry_margin=%.5f rad min_sigma=%.4f",qualified.size(),best_margin,best_sigma);
    }
    awaitPark();
    g.setJointValueTarget(chosen);
    // OMPL is randomised and a plan costs ~0.03 s: execute the shortest of
    // five accepted pregrasp routes instead of the first one.
    fc::PlanOptions shortest;shortest.best_of=prism_test::limits::kFreeRouteCandidates;shortest.attempts=shortest.best_of+2;
    EntryPreview preview;
    const bool ahead=paired_.enabled() && n_->has_parameter("preview_entry") &&
      n_->get_parameter("preview_entry").as_bool();
    // Direct transit: the park may already have brought the arm to the chosen
    // pregrasp. The paired executor still needs this arm's first goal, so send
    // a hold; the executor stretches it over the right approach.
    // Same tolerance as the waitAt(&pre) check that follows.
    const std::vector<double> now=g.getCurrentJointValues();
    const auto here=g.getCurrentPose().pose;
    const double offset=(fc::point(here)-fc::point(pre)).norm();
    const double turn=fc::rotation(here).angularDistance(fc::rotation(pre));
    // The rehearsed straight paths start from the chosen posture: the hold is
    // allowed only on that same IK branch, not merely at the same TCP pose.
    double branch=now.size()==chosen.size() ? 0. : 1e9;
    for(size_t i=0;i<now.size() && i<chosen.size();++i) branch=std::max(branch,std::abs(now[i]-chosen[i]));
    if(paired_.enabled() && n_->has_parameter("left_park_target") && offset<.0009 && turn<.009 && branch<.02) {
      moveit_msgs::msg::RobotTrajectory hold;
      hold.joint_trajectory.joint_names=g.getRobotModel()->getJointModelGroup(names_.group)->getVariableNames();
      require(hold.joint_trajectory.joint_names.size()==now.size(),"Hold trajectory joint mismatch");
      trajectory_msgs::msg::JointTrajectoryPoint p;p.positions=now;p.velocities.assign(now.size(),0.);p.accelerations.assign(now.size(),0.);
      hold.joint_trajectory.points.push_back(p);p.time_from_start=rclcpp::Duration::from_seconds(1.);hold.joint_trajectory.points.push_back(p);
      RCLCPP_INFO(n_->get_logger(),"LEFT DIRECT TRANSIT: already at the pregrasp (%.2f mm, %.4f rad); holding while the right arm approaches",offset*1000,turn);
      require(paired_.run(g,hold)==moveit::core::MoveItErrorCode::SUCCESS,"Paired hold failed");
    } else if(paired_.enabled()) {
      motion_.executePlan(shortest,nullptr,[&](const fc::Group::Plan & plan) {
        if(ahead) {
          // The action client alone sends the approach. Planning stays on the
          // calling thread and never submits motion from the predicted scene.
          auto approach=std::async(std::launch::async,[&]{return paired_.run(g,plan.trajectory);});
          const auto begin=Wall::now();
          try {
            previewEntry(plan,pick,preview);
            RCLCPP_INFO(n_->get_logger(),"ENTRY PREVIEW READY: wall=%.3f s",
              std::chrono::duration<double>(Wall::now()-begin).count());
          } catch(const std::exception & e) {
            RCLCPP_INFO(n_->get_logger(),"ENTRY PREVIEW FALLBACK: %s",e.what());
          }
          require(approach.get()==moveit::core::MoveItErrorCode::SUCCESS,"Paired approach failed");
          return;
        }
        require(paired_.run(g,plan.trajectory)==moveit::core::MoveItErrorCode::SUCCESS,"Paired approach failed");
      });
    } else motion_.executePlan(shortest,nullptr);
    motion_.waitAt(&pre,.001,.01);
    auto entry=[&]() {
      if(preview.timed) {
        const auto begin=Wall::now();
        try {
          auto verified=verifyEntry(scene(),pick,preview);
          RCLCPP_INFO(n_->get_logger(),"ENTRY PREVIEW REUSED: check=%.3f s",
            std::chrono::duration<double>(Wall::now()-begin).count());
          return verified;
        } catch(const std::exception & e) {
          RCLCPP_INFO(n_->get_logger(),"ENTRY PREVIEW FALLBACK: %s",e.what());
        }
      }
      return path(scene(),pick,entry_scale_,true,HeldPath::vertical_lift,nullptr,true);
    }();
    preview={};
    RCLCPP_INFO(n_->get_logger(),"GRASP ENTRY PLAN: scale=%.3f duration=%.3f sim s",entry_scale_,entry.getDuration());
    execute(entry,false,paired_.enabled());motion_.waitAt(&pick,.0005,.003);
    const auto before=tracker_.stable();require((fc::point(before)-fc::point(initial_)).norm()<.001,"Prism moved before closure");
    hand_.command(true,-1,dims_.x());RCLCPP_INFO(n_->get_logger(),"PRISM POST CLOSE: checking stable physical pose");const auto grasped=tracker_.stable();
    require((fc::point(grasped)-fc::point(initial_)).norm()<.002,"Prism shifted excessively during closure");
    require(contacts_.fingersFresh(1s) && !contacts_.unexpected(),"Prism grasp contact not verified");
    RCLCPP_INFO(n_->get_logger(),"PRISM POST CLOSE: reading current TCP");
    const auto tcp=g.getCurrentPose().pose;
    reference_=fc::rotation(tcp).inverse()*(fc::point(grasped)-fc::point(tcp));
    refq_=fc::rotation(tcp).inverse()*fc::rotation(grasped);
    RCLCPP_INFO(n_->get_logger(),"PRISM POST CLOSE: updating measured planning object");
    require(motion_.scene().applyCollisionObject(object(grasped)),"Cannot update measured prism");
    g.attachObject(object_id_,names_.tcp,{names_.left_finger,names_.right_finger});
    const auto deadline=Wall::now()+5s;
    while(motion_.scene().getAttachedObjects({object_id_}).empty() && Wall::now()<deadline) std::this_thread::sleep_for(100ms);
    require(!motion_.scene().getAttachedObjects({object_id_}).empty(),"Planning prism attachment unavailable");
    RCLCPP_INFO(n_->get_logger(),"PRISM POST CLOSE: planning checked lift");
    auto held=scene();held->getAllowedCollisionMatrixNonConst().setEntry(object_id_,"shelf_1_link",true);
    Pose up=tcp;up.position.z+=.04;auto lift=path(held,up,lift_scale_,true);
    RCLCPP_INFO(n_->get_logger(),"PICK LIFT PLAN: scale=%.3f duration=%.3f sim s",lift_scale_,lift.getDuration());
    execute(lift,true,paired_.enabled());motion_.waitAt(&up,.001,.003);
    const auto lifted=tracker_.stable();const double rise=lifted.position.z-initial_.position.z;
    require(std::abs(rise-.04)<.005,"Physical prism did not rise 40 mm");
    require((fc::point(lifted)-fc::point(initial_)).head<2>().norm()<.01,"Prism shifted sideways");
    motion_.setBoxCollisions({{"shelf_1_link",false}});
    motion_.checkStartState("PRISM LIFTED");
    hold();
    RCLCPP_INFO(n_->get_logger(),"PRISM PICK HOLD PASSED: rise=%.3f mm hold=%.1f sim s max_drift=%.3f mm max_angle=%.3f deg; gripper stays closed; inventory unchanged",
      rise*1000,windows_.hold,drift_*1000,angle_*180/M_PI);
    if(stage_=="pick") return;
    const auto before_exit=tracker_.stable();
    Pose out=g.getCurrentPose().pose;out.position.y+=.12;
    RCLCPP_INFO(n_->get_logger(),"PRISM SHELF EXIT START: 120 mm at lifted height; full rack collisions enabled");
    auto exit=path(scene(),out,shelf_exit_scale_,true,HeldPath::shelf_exit);
    RCLCPP_INFO(n_->get_logger(),"SHELF EXIT PLAN: scale=%.3f duration=%.3f sim s",shelf_exit_scale_,exit.getDuration());
    // Pipeline legs after the exit: the first is planned during the exit.
    std::optional<Preplan> high_preplan;Eigen::Vector3d planned_high=Eigen::Vector3d::Zero();
    if(pipeline_ && stage_!="retreat" && exit.getLastWayPoint().hasAttachedBody(object_id_)) {
      planned_high=exit.getLastWayPoint().getAttachedBody(object_id_)->getGlobalCollisionBodyTransforms().front().translation();
      planned_high.z()=stop_.z();
      high_preplan=preplan(exit.getLastWayPoint(),planned_high,carry_limits_.transitScale(),HeldPath::table_carry);
    }
    execute(exit,true,paired_.enabled());motion_.waitAt(&out,.001,.003);
    const auto after_exit=tracker_.stable();
    const Eigen::Vector3d moved=fc::point(after_exit)-fc::point(before_exit);
    require(std::abs(moved.y()-.12)<.005 && std::abs(moved.x())<.003 && std::abs(moved.z())<.003,
      "Physical prism did not follow the level 120 mm shelf exit");
    // The complete measured object must be outside the configured shelf front,
    // with at least 50 mm clearance (orientation affects its projected depth).
    const double half_y=halfExtents(fc::rotation(after_exit).toRotationMatrix()).y();
    const double clearance=after_exit.position.y-half_y-front_;
    require(clearance>.05,"Physical prism still overlaps the shelf front");
    motion_.checkStartState("PRISM OUTSIDE RACK");hold();
    const auto final=tracker_.fresh();
    RCLCPP_INFO(n_->get_logger(),"PRISM RETREAT HOLD PASSED: exit=%.3f mm front_clearance=%.3f mm hold=%.1f sim s max_drift=%.3f mm max_angle=%.3f deg final=(%.5f, %.5f, %.5f); gripper stays closed; inventory unchanged",
      moved.y()*1000,clearance*1000,windows_.hold,drift_*1000,angle_*180/M_PI,final.position.x,final.position.y,final.position.z);
    if(stage_=="retreat") return;
    require(final.position.y-halfExtents(fc::rotation(final).toRotationMatrix()).y()>front_+.05,
            "Source clearance lost during exit hold");
    source_cleared_=true;
    if(pipeline_) {
      table_monitor_=true;monitor();
      Eigen::Vector3d high=fc::point(final);high.z()=stop_.z();
      std::optional<Preplan> next=std::move(high_preplan);
      if(next) high=planned_high;   // same xy within the exit tolerance
      for(int i=0;i<2;++i) {
        const Eigen::Vector3d point=i==0 ? high : stop_;
        Pose goal=next ? next->goal : Pose{};
        auto preplanned=usePreplanned(next,i==0 ? "pipeline rise" : "pipeline stop");
        if(!preplanned) {
          if(i==0) {high=fc::point(final);high.z()=stop_.z();}
          const Eigen::Vector3d target=i==0 ? high : stop_;
          auto snapshot=scene();goal=boxTarget(snapshot->getCurrentState(),target);
          preplanned=path(snapshot,goal,carry_limits_.transitScale(),true,HeldPath::table_carry);
        }
        auto leg=std::move(*preplanned);
        if(i==0) next=preplan(leg.getLastWayPoint(),stop_,carry_limits_.transitScale(),HeldPath::table_carry);
        execute(leg,true,true);motion_.waitAt(&goal,.001,.003);
        monitor();
        require((fc::point(tracker_.stable())-(i==0 ? high : stop_)).norm()<.003,"Pipeline carry endpoint error");
      }
      staged_=true;
      RCLCPP_INFO(n_->get_logger(),"PIPELINE STAGED: object=%s y=%.4f",object_id_.c_str(),stop_.y());
    }
    waitForTablePermit();
    table_permitted_=true;
    table_monitor_=true;monitor();
    if(defer_table_plan_) {
      qualifyDeferredTableRoute();
    }
    Eigen::Vector3d raised=fc::point(tracker_.stable());
    if(!staged_ || std::abs(raised.z()-carry_target_.z())>.001) {
    raised.z()=carry_target_.z();
    RCLCPP_INFO(n_->get_logger(),"PRISM TABLE RAISE START: outside rack; target center z=%.4f",raised.z());
    auto carry_scene=scene();Pose raise_pose=boxTarget(carry_scene->getCurrentState(),raised);
    auto rise_path=path(carry_scene,raise_pose,carry_limits_.transitScale(),true,HeldPath::table_carry);
    execute(rise_path,true);motion_.waitAt(&raise_pose,.001,.003);
    }
    auto carry_scene=scene();Pose arrival=boxTarget(carry_scene->getCurrentState(),carry_target_);
    RCLCPP_INFO(n_->get_logger(),"PRISM TABLE CARRY START: desired center=(%.4f, %.4f, %.4f)",carry_target_.x(),carry_target_.y(),carry_target_.z());
    const auto table_plan_start=Wall::now();
    auto across=path(carry_scene,arrival,carry_limits_.transitScale(),true,HeldPath::table_carry,nullptr,false,/*across=*/true);
    RCLCPP_INFO(n_->get_logger(),"LEFT TABLE CARRY PLAN TIMING: wall=%.3f s",
      std::chrono::duration<double>(Wall::now()-table_plan_start).count());
    if(stage_=="table_place") {
      Eigen::Vector3d above=place_center_;above.z()+=.02;
      align_preplan_=preplan(across.getLastWayPoint(),above,alignment_scale_,HeldPath::table_alignment,place_yaw_);
    }
    execute(across,true,early_table_);motion_.waitAt(&arrival,.001,.003);hold();
    const auto arrived=tracker_.stable();monitor();
    const double error=(fc::point(arrived)-carry_target_).norm();
    require(error<.003 && std::isfinite(min_table_bottom_),"Physical prism did not reach table holding point");
    RCLCPP_INFO(n_->get_logger(),"PRISM TABLE HOLD PASSED: center_error=%.3f mm hold=%.1f sim s min_bottom_over_table=%.4f m max_drift=%.3f mm max_angle=%.3f deg final=(%.5f, %.5f, %.5f); gripper stays closed; inventory unchanged",
      error*1000,windows_.hold,min_table_bottom_,drift_*1000,angle_*180/M_PI,arrived.position.x,arrived.position.y,arrived.position.z);
    if(stage_=="table_place") place();
  }
};

int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  auto node=std::make_shared<rclcpp::Node>("prism_pick_test",rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  rclcpp::executors::MultiThreadedExecutor executor;executor.add_node(node);
  std::thread spin([&]{executor.spin();});int code=0;
  {
    std::unique_ptr<Test> test;
    try {test=std::make_unique<Test>(node);test->run();}
    catch(const std::exception &e) {
      RCLCPP_ERROR(node->get_logger(),"PRISM PICK TEST FAILED: %s",e.what());code=1;
      // Execution failures are stopped inside execute(); never open a failed grasp.
    }
    executor.cancel();spin.join();test.reset();
  }
  rclcpp::shutdown();return code;
}
