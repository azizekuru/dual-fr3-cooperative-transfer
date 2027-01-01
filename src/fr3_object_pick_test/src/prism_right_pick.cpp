#include "queue_motion_client.hpp"
// Physical right-arm prism pickup after the separate, validated left placement.
#include <future>
#include <thread>
#include <mutex>
#include <limits>
#include <optional>
#include <deque>
#include <fstream>
#include <filesystem>
#include <control_msgs/action/gripper_command.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <moveit/robot_state/attached_body.hpp>
#include <moveit/robot_state/cartesian_interpolator.hpp>
#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include "fr3_cooperative_control/arm_motion.hpp"
#include "fr3_cooperative_control/box_tracker.hpp"
#include "fr3_cooperative_control/contact_monitor.hpp"
#include "fr3_cooperative_control/controllers.hpp"
#include "checked_timing.hpp"
#include "free_motion.hpp"
#include "finger_settle.hpp"
#include "verification_windows.hpp"
#include "prism_grasp_geometry.hpp"
#include "left_park_evidence.hpp"
#include "sim_deadline.hpp"
#include "jacobian_metrics.hpp"
#include "object_timing.hpp"
#include "null_space_path.hpp"
#include "posture_rank.hpp"
#include "motion_constants.hpp"
namespace fc=fr3_cooperative_control;
using fc::Pose;using fc::Wall;using fc::require;
using namespace std::chrono_literals;

class RightHand {
  using Action=control_msgs::action::GripperCommand;
  rclcpp::Node::SharedPtr n_;
  std::array<rclcpp_action::Client<Action>::SharedPtr,2> clients_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_;
  std::mutex mutex_;
  std::array<double,2> q_{};
  std::array<Wall::time_point,2> received_{};
public:
  explicit RightHand(rclcpp::Node::SharedPtr n):n_(n) {
    sub_=n->create_subscription<sensor_msgs::msg::JointState>("/joint_states",rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::JointState::ConstSharedPtr m){
        std::lock_guard<std::mutex> lock(mutex_);
        for(size_t i=0;i<m->name.size() && i<m->position.size();++i) for(int j=0;j<2;++j)
          if(m->name[i]=="right_fr3v2_finger_joint"+std::to_string(j+1)) {q_[j]=m->position[i];received_[j]=Wall::now();}
      });
    clients_={rclcpp_action::create_client<Action>(n,"/right_gripper_controller/gripper_cmd"),
      rclcpp_action::create_client<Action>(n,"/right_gripper_finger2_controller/gripper_cmd")};
  }
  void command(bool close,double width=.04,double position=-1) {
    require(width==.04 || width==.06,"Unsupported right prism grasp width");
    require(position<0 || (position>=0 && position<=.04),"Invalid right finger setpoint");
    Action::Goal goal;goal.command.position=position>=0 ? position : (close ? width/2-.0005 : .04);goal.command.max_effort=20;
    std::array<rclcpp_action::ClientGoalHandle<Action>::SharedPtr,2> handles;
    for(int i=0;i<2;++i) {
      require(clients_[i]->wait_for_action_server(20s),"Right finger action unavailable");
      auto f=clients_[i]->async_send_goal(goal);require(f.wait_for(5s)==std::future_status::ready,"Right finger goal timeout");
      handles[i]=f.get();require(bool(handles[i]),"Right finger goal rejected");
    }
    for(int i=0;i<2;++i) {
      auto f=clients_[i]->async_get_result(handles[i]);
      if(f.wait_for(30s)!=std::future_status::ready) {
        for(int j=0;j<2;++j) clients_[j]->async_cancel_goal(handles[j]);
        throw std::runtime_error("Right gripper result timeout");
      }
      const auto result=f.get();
      require(result.code==rclcpp_action::ResultCode::SUCCEEDED ||
        (close && result.code==rclcpp_action::ResultCode::ABORTED && result.result && result.result->stalled),"Right finger action failed");
    }
    const bool adaptive=n_->has_parameter("adaptive_fingers") && n_->get_parameter("adaptive_fingers").as_bool();
    std::unique_lock<std::mutex> lock(mutex_);
    const auto start=Wall::now();
    // Short checks (opt-in): at most 250 ms; the opening checks below still run.
    const bool short_checks=n_->has_parameter("short_checks") && n_->get_parameter("short_checks").as_bool();
    const bool early=prism_test::waitForFingers(lock,adaptive,received_,q_,close,width/2,goal.command.position,
      std::chrono::milliseconds(short_checks ? 250 : 500));
    if(adaptive) RCLCPP_INFO(n_->get_logger(),"FINGER SETTLE: early=%d wait_ms=%.1f",early,
      std::chrono::duration<double,std::milli>(Wall::now()-start).count());
    for(int i=0;i<2;++i) {
      require(Wall::now()-received_[i]<1s,"Right physical finger state stale");
      require(close ? q_[i]>width/2-.0015 && q_[i]<width/2+.002 : std::abs(q_[i]-goal.command.position)<.001,
        "Right physical finger opening does not match prism width");
    }
    RCLCPP_INFO(n_->get_logger(),"RIGHT PRISM FINGERS: %.3f / %.3f mm, width=%.0f mm",q_[0]*1000,q_[1]*1000,width*1000);
  }
};

class RightPick {
  using Scene=std::shared_ptr<planning_scene::PlanningScene>;
  rclcpp::Node::SharedPtr n_;
  prism_test::QueueMotionClient paired_{n_};
  prism_test::QueueMotionClient solo_{n_,"queue_solo_action","solo"};
  bool pipeline_=false;
  bool early_table_=false;
  const fc::ObjectBinding binding_=fc::objectBindingFromNode(n_);
  const std::string object_id_=binding_.id;
  fc::ArmNames names_{"right"},left_names_{"left"};
  fc::BoxTracker box_;
  fc::ContactMonitor contacts_;
  fc::ArmMotion right_,left_;
  RightHand hand_;
  prism::LeftParkEvidence left_park_evidence_;
  // Zone-lock mode: right-arm joint history (simulation stamp, positions) so
  // the grip drift check compares the object pose with the TCP at the same
  // instant. With both arms moving the pose and joint topics arrive with
  // different delays; at 0.2 m/s 25 ms already look like 5 mm of slip.
  std::mutex right_history_mutex_;
  std::deque<std::pair<int64_t,std::array<double,7>>> right_history_;
  Wall::time_point last_aligned_=Wall::now();
  size_t unaligned_samples_=0;
  std::optional<Pose> tcpAt(int64_t stamp) {
    std::array<double,7> q{};
    {
      std::lock_guard<std::mutex> lock(right_history_mutex_);
      if(right_history_.size()<2 || stamp<right_history_.front().first || stamp>right_history_.back().first+20000000) return std::nullopt;
      auto after=std::find_if(right_history_.begin(),right_history_.end(),[stamp](const auto & s){return s.first>=stamp;});
      if(after==right_history_.end()) q=right_history_.back().second;
      else if(after==right_history_.begin() || after->first==stamp) q=after->second;
      else {
        const auto before=std::prev(after);
        const double span=double(after->first-before->first);
        if(span>20000000.) return std::nullopt;
        const double k=span>0 ? double(stamp-before->first)/span : 0.;
        for(size_t i=0;i<7;++i) q[i]=before->second[i]+k*(after->second[i]-before->second[i]);
      }
    }
    const auto state=right_.group().getCurrentState(1);
    if(!state) return std::nullopt;
    std::vector<double> joints(q.begin(),q.end());
    state->setJointGroupPositions(names_.group,joints);state->update();
    const auto & tf=state->getGlobalLinkTransform(names_.tcp);
    Pose tcp;const Eigen::Quaterniond r(tf.rotation());
    tcp.position.x=tf.translation().x();tcp.position.y=tf.translation().y();tcp.position.z=tf.translation().z();
    tcp.orientation.w=r.w();tcp.orientation.x=r.x();tcp.orientation.y=r.y();tcp.orientation.z=r.z();
    return tcp;
  }
  std::mutex left_park_mutex_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr left_park_sub_;
  bool external_left_parking_=false;
  std::string waiting_left_object_;
  std::vector<double> waiting_left_joints_;
  bool return_after_clearance_=false;
  std::vector<double> clearance_start_joints_;
  Eigen::Vector3d expected_,relative_;
  Eigen::Quaterniond relative_q_;
  Eigen::Vector3d dims_;
  bool cylinder_=false;
  double surface_,width_=0,drift_=0,angle_=0;
  bool carrying_=false;
  Pose initial_;
  std::string stage_;
  Eigen::Vector3d table_center_,table_size_,shelf_target_;
  double travel_z_,shelf_front_;
  std::vector<std::array<double,6>> environment_;
  int target_row_=3,target_col_=1;
  bool transfer_=false;
  bool probing_=false,entering_=false;
  std::array<double,5> selected_route_{};
  bool reuse_checked_shelf_route_=false;
  bool direct_route_=false;
  const char * direct_label_="DIRECT CUBE IK";
  const char * directLabel() const { return direct_label_; }
  double shelf_transit_scale_=.03;
  double entry_scale_=.03;
  double lift_scale_=.02;
  prism_test::TwoSpeedEntry two_speed_entry_;
  bool direct_right_approach_=false;
  bool geometry_rehearsal_=false;
  bool null_space_fallback_=false;
  // Plain routes first (opt-in, FR3_PLAIN_ROUTES_FIRST=1): while the direct
  // route turn fractions are qualified, a leg that needs the null-space
  // fallback rejects that fraction in a first pass. Such a path can be very
  // long (7855 points, 54 s). Only if no fraction works without it, a second
  // pass allows the fallback as before.
  bool plain_routes_first_=false;
  bool null_space_allowed_=true;
  bool reduce_route_timing_=false;
  bool object_timing_=false;
  prism_test::object_timing::Limits object_limits_;
  bool compact_routes_=false;
  // Smallest Jacobian singular value along the rehearsed paths of one posture.
  prism_test::jacobian::SigmaWatch sigma_watch_;
  double min_sigma_=prism_test::jacobian::kDefaultMinSigma;
  double retreat_scale_=.03;
  bool reduce_shelf_timing_points_=false;
  bool reduce_wrist_timing_=false;
  bool reduce_turn_timing_=false;
  using ShelfRoute=std::array<std::optional<moveit_msgs::msg::RobotTrajectory>,6>;
  struct TransitPreview {
    ShelfRoute legs{};
    double fraction;
  };
  bool searchMode() const {return stage_=="shelf_search" || stage_=="shelf_entry" || stage_=="shelf_place";}
  std::unique_ptr<fc::ContactMonitor> shelf_contacts_;
  bool seating_=false,released_=false;
  double shelf_surface_=0,release_slip_=0;
  Eigen::Vector3d seat_goal_;
  std::array<double,6> support_board_{};
  Pose release_ref_;
  double min_table_bottom_=std::numeric_limits<double>::infinity();
  void carryGeometry(const Eigen::Isometry3d & tf,bool physical=false) {
    const Eigen::Vector3d half=prism_test::halfExtents(tf.linear(),dims_,cylinder_);
    require(tf.linear()(2,2)>std::cos(physical ? .05236 : .003),
            physical ? "Right carried prism not upright (Gazebo pose)" :
                       "Right carried prism not upright (planned pose)");
    require((probing_ && !physical) || (seating_ && tf.translation().y()<shelf_front_+.034) || (physical && entering_ && tf.translation().y()<shelf_front_+.034) || tf.translation().y()+half.y()<shelf_front_-(physical ? .01 : .03),"Right prism entered shelf before qualified insertion");
    if(seating_) {
      require((tf.translation()-seat_goal_).head<2>().norm()<.003 &&
        tf.translation().z()-half.z()>=shelf_surface_-.0003 &&
        tf.translation().z()<seat_goal_.z()+.041 && tf.linear()(2,2)>std::cos(.00873),"Prism left shelf seating corridor");
    }
    for(const auto & b:environment_) {
      if(seating_ && b==support_board_) continue;
      Eigen::Vector3d gap;
      for(int i=0;i<3;++i) gap[i]=std::max(std::abs(tf.translation()[i]-b[i])-half[i]-b[i+3]/2,0.);
      require(gap.norm()>=(physical ? .005 : .015),"Right carried prism too close to table/rack");
    }
    if(std::abs(tf.translation().x()-table_center_.x())<=table_size_.x()/2+half.x()+.03 &&
       std::abs(tf.translation().y()-table_center_.y())<=table_size_.y()/2+half.y()+.03) {
      const double bottom=tf.translation().z()-half.z();
      require(bottom>table_center_.z()+table_size_.z()/2+(physical ? .01 : .03),"Right prism too low over tabletop");
      if(physical) min_table_bottom_=std::min(min_table_bottom_,bottom);
    }
  }
  Pose boxTarget(const moveit::core::RobotState & state,const Eigen::Vector3d & center,double yaw=0) {
    require(state.hasAttachedBody(object_id_),"Right transfer rehearsal lost exact prism");
    const auto & tcp=state.getGlobalLinkTransform(names_.tcp);
    const auto & box=state.getAttachedBody(object_id_)->getGlobalCollisionBodyTransforms().front();
    const Eigen::Quaterniond q=Eigen::Quaterniond(Eigen::AngleAxisd(yaw,Eigen::Vector3d::UnitZ()))*Eigen::Quaterniond(tcp.rotation());
    const Eigen::Vector3d p=center-q*(tcp.inverse()*box.translation());Pose target;
    target.position.x=p.x();target.position.y=p.y();target.position.z=p.z();
    target.orientation.w=q.w();target.orientation.x=q.x();target.orientation.y=q.y();target.orientation.z=q.z();return target;
  }
  static fc::ContactPolicy policy() {
    fc::ContactPolicy p;p.support_collision="table_top_collision_pedestal";
    p.seat_allows_support_only=true;return p;
  }
  Scene scene(fc::ArmMotion & motion) {
    auto s=std::make_shared<planning_scene::PlanningScene>(motion.group().getRobotModel());
    require(s->setPlanningSceneMsg(motion.sceneSnapshot()),"Right prism scene import failed");return s;
  }
  moveit_msgs::msg::CollisionObject object(const Pose & p,double padding=0) {
    moveit_msgs::msg::CollisionObject o;o.id=object_id_;o.header.frame_id="world";o.operation=o.ADD;
    shape_msgs::msg::SolidPrimitive shape;
    if(cylinder_) {
      shape.type=shape.CYLINDER;
      shape.dimensions={dims_.z()+2*padding,dims_.x()/2+padding};
    } else {
      shape.type=shape.BOX;
      shape.dimensions={dims_.x()+2*padding,dims_.y()+2*padding,dims_.z()+2*padding};
    }
    o.primitives={shape};o.primitive_poses={p};return o;
  }
  double bottom(const Pose & p) {
    return p.position.z-prism_test::halfExtents(fc::rotation(p).toRotationMatrix(),dims_,cylinder_).z();
  }
  bool support() {
    const auto a=contacts_.support(),b=contacts_.surfaceBox("TABLE");const auto now=Wall::now();const auto sim=n_->now().nanoseconds();
    return a.seen && b.seen && now-a.wall<1s && now-b.wall<1s && sim>=a.sim && sim-a.sim<250000000 && sim>=b.sim && sim-b.sim<250000000;
  }
  void safe() {
    if(shelf_contacts_) require(!shelf_contacts_->unexpected() && !shelf_contacts_->carryContact() && !shelf_contacts_->robotTouched("SHELF"),"Unexpected shelf contact");
    require(!contacts_.unexpected() && !contacts_.robotTouched("TABLE") && !contacts_.carryContact(),"Unexpected contact in right prism pickup");
  }
  void resting() {
    safe();const auto p=box_.fresh();
    require(support() && std::abs(bottom(p)-surface_)<.0003 && (fc::point(p)-fc::point(initial_)).norm()<.001,
      "Prism moved or lost support before right grasp");
  }
  void held() {
    safe();
    const auto [p,stamp]=box_.freshStamped();
    std::optional<Pose> aligned=solo_.enabled() ? tcpAt(stamp) : std::nullopt;
    // Zone lock: a pose sample without joint samples around its stamp (joint
    // topic lagging under load) is skipped instead of compared with an older
    // TCP, for at most 1 s; after that the check falls back to the latest TCP.
    const auto now=Wall::now();
    if(aligned) last_aligned_=now;
    const bool skip=solo_.enabled() && !aligned && now-last_aligned_<1s;
    if(!skip) {
      const Pose tcp=aligned ? *aligned : right_.group().getCurrentPose().pose;
      drift_=std::max(drift_,(fc::rotation(tcp).inverse()*(fc::point(p)-fc::point(tcp))-relative_).norm());
      angle_=std::max(angle_,relative_q_.angularDistance(fc::rotation(tcp).inverse()*fc::rotation(p)));
    } else ++unaligned_samples_;
    const bool fingers=contacts_.fingersFresh(1s);
    require(drift_<.005 && angle_<.0873 && fingers,"Right prism slipped, rotated or lost finger contact: drift="+
      std::to_string(drift_*1000)+" mm angle="+std::to_string(angle_*57.2958)+" deg fingers_fresh="+(fingers?"1":"0"));
    if(transfer_) {
      Eigen::Isometry3d tf=Eigen::Isometry3d::Identity();tf.translation()=fc::point(p);tf.linear()=fc::rotation(p).toRotationMatrix();carryGeometry(tf,true);
    } else require(bottom(p)>=surface_-.0003 && fc::rotation(p).toRotationMatrix()(2,2)>std::cos(.05236),"Right-held prism penetration/tilt");
    if(!carrying_ && bottom(p)>surface_+.002) {contacts_.setCarrying(true);if(shelf_contacts_) shelf_contacts_->setCarrying(true);carrying_=true;}
    safe();
  }
  void validate(const Scene & s,const moveit::core::RobotState & state,const fc::ArmNames & arm,bool carry_path=false) {
    const auto * g=state.getJointModelGroup(arm.group);
    require(state.satisfiesBounds(g),"Right prism path joint bounds failed");
    require(fc::ArmMotion::jointLimitMargin(state,g)>=.05,"Right prism path joint margin failed");
    require(!s->isStateColliding(state),"Right prism path full-scene collision failed");
    if(state.hasAttachedBody(object_id_)) {
      const auto & tf=state.getAttachedBody(object_id_)->getGlobalCollisionBodyTransforms().front();
      if(carry_path) {carryGeometry(tf);return;}
      const double extent=prism_test::halfExtents(tf.linear(),dims_,cylinder_).z();
      require(tf.translation().z()-extent>=surface_-.0003 &&
        (tf.translation()-fc::point(initial_)).head<2>().norm()<.001 && tf.linear()(2,2)>std::cos(.003),
        "Planned right lift leaves upright vertical prism corridor");
    }
  }
  // The full fine path has already been checked. Only reduce the timing input,
  // and reject any result that leaves the original Cartesian path.
  bool tryShelfTiming(fc::ArmMotion & motion,const Scene & s,const Pose & target,double scale,
                      const robot_trajectory::RobotTrajectory & raw,robot_trajectory::RobotTrajectory & t,
                      bool wrist,bool turn,bool general=false,bool object_limited=false) {
    if(raw.getWayPointCount()<9) return false;
    const Eigen::Vector3d start=raw.getFirstWayPoint().getGlobalLinkTransform(names_.tcp).translation();
    const Eigen::Vector3d direction=fc::point(target)-start;
    const Eigen::Quaterniond orientation(raw.getFirstWayPoint().getGlobalLinkTransform(names_.tcp).rotation());

    const auto end_orientation=fc::rotation(target);
    const double arc=orientation.angularDistance(end_orientation);
    const bool quarter_turn=raw.getWayPointCount()>=512 && direction.norm()<.01 &&
      std::abs(arc-M_PI/2)<.003;
    const bool travel=direction.norm()>(turn ? .25 : .30) && (direct_route_ || arc<.0001);
    // General route legs: any checked Cartesian leg, parameterised by
    // translation, or by rotation when the leg only turns the wrist.
    const bool by_angle=wrist || (general && direction.norm()<.001 && arc>.001);
    if(wrist ? quarter_turn : (travel || (general && (direction.norm()>=.001 || arc>.001)))) {
      const char * label=wrist ? "RIGHT WRIST" : turn ? "RIGHT TURN" : travel ? "RIGHT SHELF" : "RIGHT ROUTE";
      const auto started=Wall::now();
      robot_trajectory::RobotTrajectory candidate(raw.getRobotModel(),names_.group);
      const size_t last=raw.getWayPointCount()-1;
      for(size_t i=0;i<last;i+=8) candidate.addSuffixWayPoint(raw.getWayPoint(i),0);
      candidate.addSuffixWayPoint(raw.getWayPoint(last),0);
      const size_t timing_points=candidate.getWayPointCount();
      try {
        bool object_timed=false;
        if(object_limited) {
          // Same waypoints; only the velocity/acceleration scales change. The
          // corridor and scene checks below apply to the result unchanged.
          const auto & first=candidate.getFirstWayPoint();
          const auto * tcp_link=first.getLinkModel(names_.tcp);
          Eigen::Vector3d box=Eigen::Vector3d::Zero();
          if(first.hasAttachedBody(object_id_))
            box=first.getGlobalLinkTransform(tcp_link).inverse()*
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
        if(!object_timed) require(motion.timeWithRetry(candidate,scale,true),"Timing failed on reduced waypoints");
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
            a.interpolate(b,double(j)/samples,sample);sample.update();validate(s,sample,names_,true);
            const auto & tcp=sample.getGlobalLinkTransform(names_.tcp);
            // A wrist turn can have zero translation. Parameterize by angular
            // progress and check both translation and the full SLERP orientation.
            const double ratio=by_angle ? orientation.angularDistance(Eigen::Quaterniond(tcp.rotation()))/arc :
              (tcp.translation()-start).dot(direction)/direction.squaredNorm();
            require(ratio>=previous_ratio-1e-5 && ratio<=1.001 &&
              (tcp.translation()-start-ratio*direction).norm()<.0001 &&
              Eigen::Quaterniond(tcp.rotation()).angularDistance(orientation.slerp(ratio,end_orientation))<.0015,
              "Reduced timing left the checked Cartesian path");
            previous_ratio=ratio;
          }
        }
        const auto & endpoint=candidate.getLastWayPoint().getGlobalLinkTransform(names_.tcp);
        require((endpoint.translation()-fc::point(target)).norm()<.00005 &&
          Eigen::Quaterniond(endpoint.rotation()).angularDistance(fc::rotation(target))<.003,
          "Reduced timing changed the checked endpoint");
        t=std::move(candidate);
        RCLCPP_INFO(n_->get_logger(),"%s REDUCED TIMING PASSED: raw=%zu input=%zu wall=%.3f s",
          label,raw.getWayPointCount(),timing_points,std::chrono::duration<double>(Wall::now()-started).count());
        return true;
      } catch(const std::exception & error) {
        RCLCPP_INFO(n_->get_logger(),"%s REDUCED TIMING FALLBACK: %s",label,error.what());
      }
    }
    return false;
  }
  robot_trajectory::RobotTrajectory path(fc::ArmMotion & motion,const Scene & s,const Pose & target,double scale,bool carry_path=false,bool park_lift=false,bool straight_transit=false,bool transit=false,bool grasp_entry=false,bool wrist_probe=false,bool turn=false,bool route_leg=false) {
    if(searchMode()) {
      auto start=s->getCurrentState();start.zeroVelocities();start.zeroAccelerations();s->setCurrentState(start);
    }
    prism_test::RouteProfile profile;
    std::vector<moveit::core::RobotStatePtr> points;
    if(!motion.checkedFinePath(*s,s->getCurrentState(),target,points,prism_test::limits::kFinePathJointMargin,true)) {
      // Same line, same per-point checks against the same scene; only the
      // spare (7th) degree of freedom keeps joints off their limits. Used by
      // every straight path of both the right arm and the left park lift.
      require(null_space_fallback_ && null_space_allowed_,"Right prism fine path rejected");
      Eigen::Isometry3d goal=Eigen::Isometry3d::Identity();
      goal.translation()=fc::point(target);goal.linear()=fc::rotation(target).toRotationMatrix();
      const auto & current=s->getCurrentState();
      const auto result=prism_test::null_space::finePath(*s,current,current.getJointModelGroup(motion.names().group),
        current.getLinkModel(motion.names().tcp),goal,prism_test::limits::kFinePathJointMargin,points);
      if(!result.ok) {
        RCLCPP_WARN(n_->get_logger(),"NULL-SPACE FALLBACK FAILED: %s stopped at %.1f%% of the line: %s",park_lift ? "park lift" : "right straight path",100.*result.done,result.reason.c_str());
        throw std::runtime_error("Right prism fine path rejected");
      }
      RCLCPP_INFO(n_->get_logger(),"NULL-SPACE FALLBACK: %s completed, %zu points, min joint margin %.3f rad, push active on %d steps",
        park_lift ? "park lift" : "right straight path",points.size(),result.min_margin,result.pushed_steps);
    }
    profile.fine=prism_test::RouteProfile::Clock::now();
    for(const auto & p:points) validate(s,*p,motion.names(),carry_path);
    for(const auto & p:points) sigma_watch_.observe(*p,motion.names().group,motion.names().tcp);
    profile.validated=prism_test::RouteProfile::Clock::now();
    double raw_margin=std::numeric_limits<double>::infinity();
    if(prism_test::rehearsalOnly())
      for(const auto & p:points)
        raw_margin=std::min(raw_margin,fc::ArmMotion::jointLimitMargin(*p,p->getJointModelGroup(motion.names().group)));
    if(prism_test::rehearsalOnly() && raw_margin>=prism_test::kRehearsalMarginReserve) {
      // Rehearsal: every fine-path state is already validated above and stays
      // clear of the joint-limit margin. The result is never executed, so it
      // is returned untimed.
      require(!park_lift,"Parking lift cannot be a rehearsal");
      robot_trajectory::RobotTrajectory checked(motion.group().getRobotModel(),motion.names().group);
      for(const auto & p:points) checked.addSuffixWayPoint(*p,0.);
      const auto & end=checked.getLastWayPoint().getGlobalLinkTransform(motion.tcp());
      require((end.translation()-fc::point(target)).norm()<.00005 && Eigen::Quaterniond(end.rotation()).angularDistance(fc::rotation(target))<.003,
        "Right prism rehearsal endpoint diverged");
      return checked;
    }
    robot_trajectory::RobotTrajectory t(motion.group().getRobotModel(),motion.names().group);
    robot_trajectory::RobotTrajectory raw(motion.group().getRobotModel(),motion.names().group);
    // Raw points stay local and read-only. Timing always modifies independent states.
    if(compact_routes_) {
      for(const auto & p:points) raw.addSuffixWayPoint(p,0);
    } else {
      for(const auto & p:points) t.addSuffixWayPoint(*p,0);
      raw=robot_trajectory::RobotTrajectory(t,true);
    }
    profile.prepared=prism_test::RouteProfile::Clock::now();
    const bool wrist=reduce_wrist_timing_ && wrist_probe;
    const bool general=route_leg && reduce_route_timing_;
    const bool reduced=carry_path && (wrist || general || (reduce_shelf_timing_points_ && (straight_transit || turn))) &&
      tryShelfTiming(motion,s,target,scale,raw,t,wrist,turn,general,transit && object_timing_ && &motion==&right_);
    if(compact_routes_ && !reduced) {
      const auto before=prism_test::RouteProfile::Clock::now();
      t=robot_trajectory::RobotTrajectory(raw,true);
      profile.prepared+=prism_test::RouteProfile::Clock::now()-before;
    }
    const bool diagnostic=grasp_entry && prism_test::exerciseEntryRecovery();
    if(diagnostic) RCLCPP_WARN(n_->get_logger(),"ENTRY TIMING TEST: simulating timing failure");
    const bool two_speed=grasp_entry && two_speed_entry_.enabled && !diagnostic && !reduced &&
      prism_test::twoSpeedEntryTiming(motion,raw,t,two_speed_entry_.fast_scale,scale,two_speed_entry_.slow_distance,
        [&](const moveit::core::RobotState & p){validate(s,p,motion.names(),carry_path);},n_->get_logger());
    const bool timed=two_speed || reduced || (!diagnostic && motion.timeWithRetry(t,scale,true)) ||
      (grasp_entry && prism_test::recoverEntryTiming(motion,raw,t,scale,
        [&](const moveit::core::RobotState & p){validate(s,p,motion.names(),carry_path);},n_->get_logger()));
    // Only the empty 80 mm parking lift has this simulation-time budget.
    constexpr double park_budget_s=30.;
    const auto valid_lift=[&]{return t.getDuration()>0 && t.getDuration()<=park_budget_s;};
    const auto validate_timed=[&](robot_trajectory::RobotTrajectory & timed) {
      for(size_t i=0;i<timed.getWayPointCount();++i) validate(s,timed.getWayPoint(i),motion.names(),carry_path);
      if(park_lift && !(timed.getDuration()>0 && timed.getDuration()<=park_budget_s))
        throw std::runtime_error("park lift timing outside budget");
    };
    if(!timed || (park_lift && !valid_lift())) {
      RCLCPP_WARN(n_->get_logger(),"PRISM TIMING FALLBACK: TOTG success=%d duration=%.3f s park_lift=%d",int(timed),timed?t.getDuration():0.,int(park_lift));
      if(!prism_test::stepDownTiming(motion,raw,t,scale,validate_timed,n_->get_logger(),park_lift ? "park lift" : "right"))
        t=prism_test::checkedTiming(raw,motion.tcp(),scale,[&](const moveit::core::RobotState & p){validate(s,p,motion.names(),carry_path);});
    }
    try {
      for(size_t i=0;i<t.getWayPointCount();++i) validate(s,t.getWayPoint(i),motion.names(),carry_path);
    } catch(const std::exception & e) {
      RCLCPP_WARN(n_->get_logger(),"PRISM TIMING RECHECK: %s; trying lower TOTG scales",e.what());
      if(!prism_test::stepDownTiming(motion,raw,t,scale,validate_timed,n_->get_logger(),park_lift ? "park lift recheck" : "right recheck")) {
        if(!searchMode()) throw;
        RCLCPP_WARN(n_->get_logger(),"PRISM SEARCH TIMING RECHECK: checking exact-path alternative");
        t=prism_test::checkedTiming(raw,motion.tcp(),scale,[&](const moveit::core::RobotState & p){validate(s,p,motion.names(),carry_path);});
        for(size_t i=0;i<t.getWayPointCount();++i) validate(s,t.getWayPoint(i),motion.names(),carry_path);
      }
    }
    require(!park_lift || valid_lift(),"Left parking lift timing outside budget after checked fallback");
    const auto & end=t.getLastWayPoint().getGlobalLinkTransform(motion.tcp());
    require((end.translation()-fc::point(target)).norm()<.00005 && Eigen::Quaterniond(end.rotation()).angularDistance(fc::rotation(target))<.003,
      "Right prism timed endpoint diverged");
    if(carry_path) {
      moveit_msgs::msg::RobotTrajectory msg;t.getRobotTrajectoryMsg(msg);
      carry_limits_.apply(motion,msg,transit,"RIGHT PRISM SHELF CARRY");
      t.setRobotTrajectoryMsg(raw.getFirstWayPoint(),msg);
    }
    profile.report(n_->get_logger(),points.size(),compact_routes_,reduced);
    return t;
  }
  void verifyWaitingLeftJoints(const moveit::core::RobotState & state) {
    if(waiting_left_joints_.empty()) return;
    std::vector<double> current;
    state.copyJointGroupPositions(left_names_.group,current);
    require(current.size()==waiting_left_joints_.size(),"Missing waiting left-arm joint state");
    for(size_t i=0;i<current.size();++i)
      require(std::abs(current[i]-waiting_left_joints_[i])<.003,"Left arm moved during table clearance");
  }
  // OMPL routes are randomised: the same goal can get a short or a needlessly
  // long route. Planning costs ~0.03 s, so collect up to kFreeRouteCandidates
  // checked routes and keep the shortest (by planned duration). A rejected
  // route is simply replaced; the joint target must already be set.
  static constexpr int kFreeRouteCandidates=prism_test::limits::kFreeRouteCandidates;
  static double planSeconds(const fc::Group::Plan & plan) {
    const auto & points=plan.trajectory.joint_trajectory.points;
    return points.empty() ? 0. : rclcpp::Duration(points.back().time_from_start).seconds();
  }
  void logRouteChoice(const std::string & label,const std::vector<double> & durations,double best) {
    if(durations.size()<2) return;
    std::ostringstream all;all<<std::fixed<<std::setprecision(2);
    for(size_t i=0;i<durations.size();++i) all<<(i ? ", " : "")<<durations[i];
    RCLCPP_INFO(n_->get_logger(),"FREE ROUTE SELECTED: %s shortest of %zu checked plans, %.2f s (all: %s)",
      label.c_str(),durations.size(),best,all.str().c_str());
  }
  // `label` names the route in logs; `failure` is the error text when no route passes.
  fc::Group::Plan planCheckedRoute(fc::ArmMotion & motion,const Scene & s,const moveit::core::RobotState & start,
      const std::string & label,const std::string & failure,int attempts=3) {
    auto & g=motion.group();std::string reason;
    fc::Group::Plan best;std::vector<double> durations;double best_s=-1.;
    const int limit=attempts+kFreeRouteCandidates-1;
    for(int attempt=1;attempt<=limit && static_cast<int>(durations.size())<kFreeRouteCandidates;++attempt) {
      fc::Group::Plan plan;g.setStartState(start);
      if(g.plan(plan)==moveit::core::MoveItErrorCode::SUCCESS) {
        try {
          motion.adaptFreeSpeed(plan);
          checkPlan(motion,s,plan,start);
          const double d=planSeconds(plan);durations.push_back(d);
          if(best_s<0 || d<best_s) {best=plan;best_s=d;}
          continue;
        }
        catch(const std::exception & e) {reason=e.what();}
      } else reason="MoveIt planning failed";
      RCLCPP_WARN(n_->get_logger(),"%s: attempt %d/%d rejected (%s)%s",failure.c_str(),attempt,limit,
        reason.c_str(),attempt<limit ? "; replanning" : "");
    }
    if(best_s<0) throw std::runtime_error(failure+" after "+std::to_string(limit)+" attempts: "+reason);
    logRouteChoice(label,durations,best_s);
    return best;
  }
  void returnAfterClearance() {
    auto snapshot=scene(right_);
    auto & group=right_.group();
    group.setStartState(snapshot->getCurrentState());
    require(group.setJointValueTarget(clearance_start_joints_),"Invalid clearance return posture");
    const auto plan=planCheckedRoute(right_,snapshot,snapshot->getCurrentState(),"right clearance return","No right-arm clearance return route");
    execute(right_,plan.trajectory,false);
    right_.waitAt(nullptr);
    const auto reached=group.getCurrentJointValues();
    require(reached.size()==clearance_start_joints_.size(),"Missing measured clearance return posture");
    for(size_t i=0;i<reached.size();++i)
      require(std::abs(reached[i]-clearance_start_joints_[i])<.003,"Right arm did not return to its clearance start posture");
    RCLCPP_INFO(n_->get_logger(),"RIGHT CLEARANCE RETURN PASSED");
  }
  void execute(fc::ArmMotion & motion,const moveit_msgs::msg::RobotTrajectory & msg,bool holding,bool pair=false) {
    require(!external_left_parking_ || motion.names().group==names_.group,
      "Coordinated right actor cannot send a left-arm trajectory");
    const auto current=motion.group().getCurrentState(3);require(bool(current) && !msg.joint_trajectory.points.empty(),"Missing execution start state");
    verifyWaitingLeftJoints(*current);
    for(size_t i=0;i<msg.joint_trajectory.joint_names.size();++i)
      require(std::abs(current->getVariablePosition(msg.joint_trajectory.joint_names[i])-msg.joint_trajectory.points.front().positions[i])<.01,
        "Right prism execution start mismatch");
    prism_test::jacobian::logReport(n_->get_logger(),*current,motion.names().group,motion.names().tcp,msg,pair);
    // Zone-lock mode (opt-in): unpaired motions also go to the executor,
    // which drives both arm controllers independently.
    auto result=std::async(std::launch::async,[&]{
      return pair ? paired_.run(motion.group(),msg) : solo_.enabled() ? solo_.run(motion.group(),msg) : motion.group().execute(msg);});
    try {
      const double planned=rclcpp::Duration(msg.joint_trajectory.points.back().time_from_start).seconds();
      // Budget in simulated progress: a slow simulation is not a failed motion.
      prism_test::SimDeadline deadline(n_->get_clock(),std::max(pair ? 310. : 125.,3.*planned+30.));
      while(result.wait_for(100ms)!=std::future_status::ready) {
        deadline.check(motion.names().group==left_names_.group?"Left parking execution timeout":"Right prism execution timeout");if(holding) held();else if(released_) releasedSample();else resting();
        if(!waiting_left_joints_.empty()) {
          const auto observed=motion.group().getCurrentState(1);
          require(bool(observed),"Waiting left-arm state became unavailable");
          verifyWaitingLeftJoints(*observed);
        }
      }
      require(result.get()==moveit::core::MoveItErrorCode::SUCCESS,"Right prism execution failed");
      if(holding) held();else if(released_) releasedSample();else resting();
    }catch(...) {if(pair) paired_.cancel();else solo_.cancel();motion.group().stop();if(result.valid()) result.wait();throw;}
  }
  void execute(fc::ArmMotion & motion,robot_trajectory::RobotTrajectory & t,bool holding,bool pair=false) {
    moveit_msgs::msg::RobotTrajectory msg;t.getRobotTrajectoryMsg(msg);execute(motion,msg,holding,pair);
  }
  void checkPlan(fc::ArmMotion & motion,const Scene & s,const fc::Group::Plan & plan,const moveit::core::RobotState & start) {
    robot_trajectory::RobotTrajectory t(motion.group().getRobotModel(),motion.names().group);t.setRobotTrajectoryMsg(start,plan.trajectory);
    for(size_t i=0;i<t.getWayPointCount();++i) {
      validate(s,t.getWayPoint(i),motion.names());if(i==0) continue;
      const auto & a=t.getWayPoint(i-1);const auto & b=t.getWayPoint(i);double delta=0;
      for(const auto & name:t.getGroup()->getVariableNames()) delta=std::max(delta,std::abs(a.getVariablePosition(name)-b.getVariablePosition(name)));
      const int samples=std::max(2,static_cast<int>(std::ceil(delta/.005)));auto p=a;
      for(int k=1;k<samples;++k) {a.interpolate(b,double(k)/samples,p);p.update();validate(s,p,motion.names());}
    }
  }
  // Direct transit goes to the next pregrasp; ready is always the fallback.
  std::optional<fc::Group::Plan> parkRoute(const Scene & s,const moveit::core::RobotState & start,const char * when,int attempts) {
      auto & g=left_.group();
      const std::vector<double> ready_pose(prism::LeftParkEvidence::target.begin(),prism::LeftParkEvidence::target.end());
      if(!left_park_target_.empty()) {
        try {
          g.setJointValueTarget(left_park_target_);
          auto plan=planCheckedRoute(left_,s,start,"left direct transit","Left direct transit plan rejected",attempts);
          RCLCPP_INFO(n_->get_logger(),"LEFT DIRECT TRANSIT: park goes to the next left pregrasp (%s)",when);
          return plan;
        } catch(const std::exception & e) {
          RCLCPP_WARN(n_->get_logger(),"LEFT DIRECT TRANSIT FALLBACK (%s): %s; trying ready",when,e.what());
        }
      }
      try {
        g.setJointValueTarget(ready_pose);
        return planCheckedRoute(left_,s,start,"left park","Left parking plan rejected",attempts);
      } catch(const std::exception & e) {
        RCLCPP_WARN(n_->get_logger(),"LEFT PARK ROUTE (%s) rejected: %s",when,e.what());
      }
      return std::nullopt;
  }
  // Early park (opt-in): the node starts with the left task, waits for the
  // planned table-retreat end joints, plans the park from there while the left
  // actor retreats and verifies, then runs it as soon as the left task passed.
  // Before moving, the route is checked again on a fresh scene (right arm and
  // objects as they are now) and the left arm must be at the shared retreat
  // joints; otherwise the park is planned normally.
  std::string retreat_joints_file_,left_done_file_;
  // Zone lock: written by the coordinator after the park actor verified the
  // parked left arm. The left arm moves on to its next task without waiting
  // for the right actor, so the right actor may no longer see it parked.
  std::string left_park_done_file_;
  void awaitFile(const std::string & file,double budget_s,const char * what) {
    prism_test::SimDeadline deadline(n_->get_clock(),budget_s);
    while(!std::filesystem::exists(file)) {
      require(rclcpp::ok(),std::string("Interrupted while waiting for ")+what);
      deadline.check(std::string("Timeout waiting for ")+what);
      std::this_thread::sleep_for(50ms);
    }
  }
  std::vector<double> awaitRetreatJoints() {
    const auto begin=Wall::now();
    awaitFile(retreat_joints_file_,900.,"the left table retreat joints");
    std::ifstream in(retreat_joints_file_);std::vector<double> joints;double v;
    while(in>>v) joints.push_back(v);
    require(joints.size()==7 && std::all_of(joints.begin(),joints.end(),[](double x){return std::isfinite(x);}),
      "Invalid shared left retreat joints");
    RCLCPP_INFO(n_->get_logger(),"EARLY PARK: retreat joints received after %.1f s; preplanning the park",
      std::chrono::duration<double>(Wall::now()-begin).count());
    return joints;
  }
  void parkLeftPreplanned(const std::vector<double> & retreat) {
    require(!external_left_parking_,"Left parking belongs to the coordinator in external mode");
    auto & g=left_.group();
    std::optional<fc::Group::Plan> parking;
    left_.assumeJoints(left_names_.group,retreat);
    try {
      auto s=scene(left_);
      g.setPlanningTime(2);
      parking=parkRoute(s,s->getCurrentState(),"preplanned from the shared table retreat",1);
    } catch(const std::exception & e) {
      RCLCPP_WARN(n_->get_logger(),"EARLY PARK: preplan failed: %s",e.what());parking.reset();
    }
    g.setPlanningTime(10);left_.clearAssumedJoints();
    const auto begin=Wall::now();
    awaitFile(left_done_file_,600.,"the left task result");
    const double waited=std::chrono::duration<double>(Wall::now()-begin).count();
    // The left fingers touched the object during its release: that belonged
    // to the left actor. Start this actor's contact record now, then check.
    contacts_.clearLatched();if(shelf_contacts_) shelf_contacts_->clearLatched();
    std::this_thread::sleep_for(300ms);resting();
    if(parking) {
      try {
        left_.checkStartState("LEFT BEFORE PREPLANNED PARK");
        auto s=scene(left_);const auto & now=s->getCurrentState();
        std::vector<double> q;now.copyJointGroupPositions(left_names_.group,q);
        require(q.size()==retreat.size(),"Missing left joint state");
        double offset=0;for(size_t i=0;i<q.size();++i) offset=std::max(offset,std::abs(q[i]-retreat[i]));
        require(offset<.005,"left arm is not at the shared retreat joints ("+std::to_string(offset)+" rad)");
        checkPlan(left_,s,*parking,now);
        g.setStartStateToCurrentState();
        RCLCPP_INFO(n_->get_logger(),"EARLY PARK: preplanned route revalidated on a fresh scene after %.1f s wait (start offset %.4f rad), route=%.3f s",
          waited,offset,planSeconds(*parking));
        execute(left_,parking->trajectory,false);left_.waitAt(nullptr);
        resting();RCLCPP_INFO(n_->get_logger(),"PRISM LEFT PARK PASSED");
        return;
      } catch(const std::exception & e) {
        RCLCPP_WARN(n_->get_logger(),"EARLY PARK FALLBACK: %s; planning the park now",e.what());
      }
    } else RCLCPP_WARN(n_->get_logger(),"EARLY PARK FALLBACK: no preplanned route; planning the park now");
    parkLeft();
  }
  void parkLeft() {
    require(!external_left_parking_,"Left parking belongs to the coordinator in external mode");
    left_.checkStartState("LEFT BEFORE RIGHT PRISM PICK");
    auto s=scene(left_);auto & g=left_.group();
    const auto route=[&](const moveit::core::RobotState & start,const char * when,int attempts) {
      return parkRoute(s,start,when,attempts);
    };
    // The table retreat already cleared the fingers from the placed object:
    // plan the checked free route from there first, with a short planning
    // budget. The 8 cm vertical lift is the fallback when no route is found.
    g.setPlanningTime(2);
    auto parking=route(s->getCurrentState(),"from the table retreat",1);
    g.setPlanningTime(10);
    if(parking) {
      g.setStartStateToCurrentState();
      RCLCPP_INFO(n_->get_logger(),"PRISM LEFT PARK PLAN PASSED: no lift, route=%.3f s",planSeconds(*parking));
    } else {
      RCLCPP_WARN(n_->get_logger(),"PRISM LEFT PARK LIFT FALLBACK: no route from the table retreat; lifting 8 cm first");
      Pose up=g.getCurrentPose().pose;up.position.z+=.08;
      auto lift=path(left_,s,up,.08,false,true);const auto raised=lift.getLastWayPoint();
      parking=route(raised,"after the lift",3);g.setStartStateToCurrentState();
      require(parking.has_value(),"Left parking plan rejected");
      RCLCPP_INFO(n_->get_logger(),"PRISM LEFT PARK PLAN PASSED: lift=%.3f s (%zu points), route=%.3f s",
        lift.getDuration(),lift.getWayPointCount(),planSeconds(*parking));
      execute(left_,lift,false);left_.waitAt(&up,.001,.003);
      RCLCPP_INFO(n_->get_logger(),"PRISM LEFT PARK LIFT VERIFIED: moving to the park pose");
    }
    require(!parking->trajectory.joint_trajectory.points.empty(),"Empty left parking trajectory");
    execute(left_,parking->trajectory,false);left_.waitAt(nullptr);
    resting();RCLCPP_INFO(n_->get_logger(),"PRISM LEFT PARK PASSED");
  }
  // Park overlap: plan while the park actor brings the left arm to ready.
  // Snapshots assume ready; the first right motion waits for the verified park.
  bool plan_during_left_park_=false;
  // Direct transit: the park may end at the next left pregrasp (ready is the
  // fallback). Empty when the park targets ready only.
  std::vector<double> left_park_target_;
  void awaitLeftPark() {
    if(!right_.assumingJoints()) return;
    right_.clearAssumedJoints();
    const auto begin=Wall::now();
    verifyLeftParked(120s);
    RCLCPP_INFO(n_->get_logger(),"LEFT PARK OVERLAP: park verified after %.1f s wait; right motion starts from measured states",
      std::chrono::duration<double>(Wall::now()-begin).count());
  }
  void verifyLeftParked(std::chrono::seconds limit=5s) {
    const auto deadline=Wall::now()+limit;
    bool ready=false,by_park_actor=false;
    while(rclcpp::ok() && Wall::now()<deadline) {
      {std::lock_guard<std::mutex> lock(left_park_mutex_);
        ready=left_park_evidence_.ready(std::chrono::duration<double>(Wall::now().time_since_epoch()).count());}
      if(ready) break;
      if(!left_park_done_file_.empty() && std::filesystem::exists(left_park_done_file_)) {by_park_actor=true;break;}
      resting();std::this_thread::sleep_for(50ms);
    }
    if(by_park_actor) {
      resting();
      RCLCPP_INFO(n_->get_logger(),"ZONE LOCK PARK VERIFIED: the park actor verified the parked left arm; the left arm may already be on its next task");
      return;
    }
    require(ready,"External left parking not physically verified: fresh stationary ready-state required");
    left_.checkStartState("EXTERNALLY PARKED LEFT");resting();
    RCLCPP_INFO(n_->get_logger(),"PRISM EXTERNAL LEFT PARK VERIFIED: fresh stationary ready-state; right actor sends no left trajectory");
  }
  void shelfRoute(const Scene & s,bool run,double yaw=0) {
    const auto & start=s->getCurrentState();
    const auto & body=start.getAttachedBody(object_id_)->getGlobalCollisionBodyTransforms().front();
    Eigen::Vector3d high=body.translation();high.z()=travel_z_;
    Eigen::Vector3d middle(shelf_target_.x(),table_center_.y()+table_size_.y()/2+.20,travel_z_);
    Eigen::Vector3d low=middle;low.z()=shelf_target_.z();
    const std::array<Eigen::Vector3d,4> centers{high,middle,low,shelf_target_};
    for(size_t i=0;i<centers.size();++i) {
      // Shelf-front holding preserves the qualified grasp orientation. Shelf
      // insertion will need its own orientation and clearance qualification.
      Pose target=boxTarget(s->getCurrentState(),centers[i],i==1 ? yaw : 0.);
      auto leg=path(right_,s,target,.06,true);
      if(run) {
        RCLCPP_INFO(n_->get_logger(),"RIGHT PRISM SHELF LEG %zu/4: center=(%.4f, %.4f, %.4f)",i+1,centers[i].x(),centers[i].y(),centers[i].z());
        execute(right_,leg,true);right_.waitAt(&target,.001,.003);
        require(s->setPlanningSceneMsg(right_.sceneSnapshot()),"Right shelf scene refresh failed");
      } else s->setCurrentState(leg.getLastWayPoint());
    }
    RCLCPP_INFO(n_->get_logger(),run ? "RIGHT PRISM SHELF ROUTE EXECUTED" : "RIGHT PRISM SHELF ROUTE PREFLIGHT PASSED");
  }
  robot_trajectory::RobotTrajectory revalidateShelfLeg(const Scene & s,
    const moveit_msgs::msg::RobotTrajectory & saved,const Pose & goal) {
    const auto & start=s->getCurrentState();
    const auto * body=start.getAttachedBody(object_id_);
    require(body && body->getAttachedLinkName()==names_.tcp,"Held object attachment changed");
    const auto measured=box_.fresh();
    const auto & attached=body->getGlobalCollisionBodyTransforms().front();
    require((fc::point(measured)-attached.translation()).norm()<.001 &&
      fc::rotation(measured).angularDistance(Eigen::Quaterniond(attached.rotation()))<.003,
      "Measured held object pose differs from the planning attachment");
    return checkShelfGeometry(s,saved,goal);
  }
  robot_trajectory::RobotTrajectory checkShelfGeometry(const Scene & s,
    const moveit_msgs::msg::RobotTrajectory & saved,const Pose & goal) {
    const auto & start=s->getCurrentState();
    robot_trajectory::RobotTrajectory leg(start.getRobotModel(),names_.group);
    leg.setRobotTrajectoryMsg(start,saved);
    require(leg.getWayPointCount()>1,"Saved shelf trajectory is empty");
    const auto & end=leg.getLastWayPoint().getGlobalLinkTransform(names_.tcp);
    require((end.translation()-fc::point(goal)).norm()<.0005 &&
      Eigen::Quaterniond(end.rotation()).angularDistance(fc::rotation(goal))<.0015,
      "Current shelf endpoint differs from the saved endpoint");
    const auto & joints=leg.getGroup()->getVariableNames();
    for(const auto & joint:joints)
      require(std::abs(start.getVariablePosition(joint)-leg.getFirstWayPoint().getVariablePosition(joint))<.001,
        "Current joints differ from the saved shelf start");
    validate(s,start,names_,true);
    for(size_t i=0;i<leg.getWayPointCount();++i) {
      const auto & target=leg.getWayPoint(i);
      const auto & prior=i ? leg.getWayPoint(i-1) : start;
      validate(s,target,names_,true);
      double delta=0.;
      for(const auto & joint:joints)
        delta=std::max(delta,std::abs(prior.getVariablePosition(joint)-target.getVariablePosition(joint)));
      const int samples=std::max(i ? 1 : 2,static_cast<int>(std::ceil(delta/.005)));
      auto state=prior;
      for(int k=1;k<samples;++k) {
        prior.interpolate(target,double(k)/samples,state);state.update();validate(s,state,names_,true);
      }
    }
    return leg;
  }
  // Discard expensive dead ends on a private scene. No coarse trajectory is
  // retained or sent to a controller. Selected profiles still run path() in full.
  void screenLeg(const Scene & s,const Pose & goal,size_t index) {
    auto state=s->getCurrentState();
    const auto * group=state.getJointModelGroup(names_.group);
    Eigen::Isometry3d target=Eigen::Isometry3d::Identity();
    target.translation()=fc::point(goal);target.linear()=fc::rotation(goal).toRotationMatrix();
    std::vector<moveit::core::RobotStatePtr> points;
    const auto valid=[&](moveit::core::RobotState * p,const moveit::core::JointModelGroup * g,const double * q) {
      p->setJointGroupPositions(g,q);p->update();
      return p->satisfiesBounds(g) && fc::ArmMotion::jointLimitMargin(*p,g)>=.05 &&
        !s->isStateColliding(*p,names_.group);
    };
    const double fraction=moveit::core::CartesianInterpolator::computeCartesianPath(
      &state,group,points,state.getLinkModel(names_.tcp),target,true,
      moveit::core::MaxEEFStep(.003,.025),moveit::core::CartesianPrecision{.0001,.001,.0001},
      valid,kinematics::KinematicsQueryOptions());
    if(fraction<.999 || points.size()<2)
      throw std::runtime_error("Lower shelf screen stopped at leg "+std::to_string(index+1));
    s->setCurrentState(*points.back());
  }
  void searchRoute(const Scene & s,double height,double turn_x,double turn_y,double front_y,double yaw,
    bool run=false,ShelfRoute * saved=nullptr,bool screen=false,bool direct=false,double turn_fraction=-1.,
    bool stop_before_entry=false,const TransitPreview * preview=nullptr) {
    require(!stop_before_entry || (direct && !run && !preview),"Preview must not execute");
    require(!preview || (!run && direct && !screen && saved && !stop_before_entry &&
      preview->fraction==turn_fraction),"Preview can only seed the matching rehearsal");
    require(!screen || (!run && !saved),"Screening cannot execute or cache motion");
    require(!direct || (direct_route_ && (!paired_.enabled() || (pipeline_ && turn_fraction>=0.))),
            "Direct paired transfer requires both transit legs");
    const auto box=s->getCurrentState().getAttachedBody(object_id_)->getGlobalCollisionBodyTransforms().front();
    Eigen::Vector3d high=box.translation();high.z()=height;
    const Eigen::Vector3d turn(turn_x,turn_y,height);
    const Eigen::Vector3d front(shelf_target_.x(),front_y,height);
    Eigen::Vector3d low=front;low.z()=shelf_target_.z();
    size_t index=0;
    const auto advance=[&](const Eigen::Vector3d & center,double angle=0.) {
      const size_t leg_index=index++;
      const auto & state=s->getCurrentState();
      const auto target=boxTarget(state,center,angle);
      const auto & tcp=state.getGlobalLinkTransform(names_.tcp);
      if((tcp.translation()-fc::point(target)).norm()<1e-6 &&
         Eigen::Quaterniond(tcp.rotation()).angularDistance(fc::rotation(target))<1e-6) {
        require(!direct || !paired_.enabled() || (leg_index!=1 && leg_index!=3 && leg_index!=5),
                "Direct route would skip a paired motion");
        return;
      }
      if(screen) {screenLeg(s,target,leg_index);return;}
      const auto plan_start=Wall::now();
      std::optional<robot_trajectory::RobotTrajectory> checked;
      if(preview && (leg_index==1 || leg_index==3 || leg_index==4) && preview->legs[leg_index]) {
        try {
          checked=checkShelfGeometry(s,*preview->legs[leg_index],target);
          RCLCPP_INFO(n_->get_logger(),"TRANSIT PREVIEW CHECKED: leg=%zu",leg_index+1);
        } catch(const std::exception & e) {
          RCLCPP_INFO(n_->get_logger(),"TRANSIT PREVIEW REPLAN: leg=%zu (%s)",leg_index+1,e.what());
        }
      }
      if(run && saved && (*saved)[leg_index]) {
        try {
          checked=revalidateShelfLeg(s,*(*saved)[leg_index],target);
          RCLCPP_INFO(n_->get_logger(),"RIGHT SHELF LEG REUSED: leg=%zu",leg_index+1);
        } catch(const std::exception & error) {
          RCLCPP_INFO(n_->get_logger(),"RIGHT SHELF LEG REPLANNED: leg=%zu (%s)",leg_index+1,error.what());
        }
      }
      // Keep the initial lift and final insertion at their original scale.
      // Use the same timing for rehearsal, replanning and execution.
      const bool transit=leg_index>=1 && leg_index<=4;
      const double scale=transit ? shelf_transit_scale_ : .03;
      const bool straight=leg_index==3 || leg_index==4;
      // Only the unsaved standard-route rehearsal has a stationary wrist turn.
      const bool wrist_probe=!run && !saved && !direct && leg_index==2;
      const bool turn_timing=reduce_turn_timing_ && leg_index==1;
      auto leg=checked ? std::move(*checked) : path(right_,s,target,scale,true,false,straight,transit,false,wrist_probe,turn_timing,/*route_leg=*/true);
      if(run) {
        const double plan_wall=std::chrono::duration<double>(Wall::now()-plan_start).count();
        RCLCPP_INFO(n_->get_logger(),"PRISM ENTRY LEG: center=(%.4f,%.4f,%.4f) yaw=%.0f",center.x(),center.y(),center.z(),angle*180/M_PI);
        const auto execute_start=Wall::now();
        const bool paired_leg=leg_index==1 || (pipeline_ && (leg_index==3 || leg_index==5));
        execute(right_,leg,true,paired_.enabled() && paired_leg);right_.waitAt(&target,.001,.003);
        RCLCPP_INFO(n_->get_logger(),"RIGHT SHELF LEG TIMING: planning_wall=%.3f s execution_wall=%.3f s trajectory_sim=%.3f s",
          plan_wall,std::chrono::duration<double>(Wall::now()-execute_start).count(),leg.getDuration());
        require(s->setPlanningSceneMsg(right_.sceneSnapshot()),"Prism entry scene refresh failed");
      } else {
        require(!saved || !prism_test::rehearsalOnly(),"A rehearsal cannot save an executable shelf leg");
        if(saved) leg.getRobotTrajectoryMsg((*saved)[leg_index].emplace());
        s->setCurrentState(leg.getLastWayPoint());
      }
    };
    advance(high);
    if(direct) {
      // Keep the slot numbers for descent and insertion. The Cartesian IK
      // interpolator turns the wrist during travel, keeping the object upright.
      if(turn_fraction>=0.) advance(turn,yaw*turn_fraction);
      index=3;
      advance(front,turn_fraction<0. ? yaw : yaw*(1.-turn_fraction));
    } else {
      advance(turn);advance(turn,yaw);advance(front);
    }
    advance(low);
    if(stop_before_entry) return;
    auto inside=low;inside.y()=shelf_front_+.03;
    probing_=true;
    try {if(run) entering_=true;advance(inside);probing_=false;}catch(...) {probing_=false;throw;}
  }
  // The lift monitor alone reads live feedback. The worker only rehearses
  // on its own snapshot and never enters the insertion or placement modes.
  std::optional<TransitPreview> previewTransit(const Scene & predicted) {
    const auto begin=Wall::now();
    const auto r=selected_route_;
    for(double fraction:{-1.,.5,.75,1.,.25,0.}) {
      if(paired_.enabled() && fraction<0.) continue;
      try {
        searchRoute(predicted->diff(),r[0],r[1],r[2],r[3],r[4],false,nullptr,true,true,fraction,true);
      } catch(const std::exception &) { continue; }
      TransitPreview draft{};
      draft.fraction=fraction;
      searchRoute(predicted,r[0],r[1],r[2],r[3],r[4],false,&draft.legs,false,true,fraction,true);
      RCLCPP_INFO(n_->get_logger(),"TRANSIT PREVIEW READY: fraction=%.2f wall=%.3f s",fraction,
        std::chrono::duration<double>(Wall::now()-begin).count());
      return draft;
    }
    return std::nullopt;
  }
  void probeInsertion() {
    // Read-only rehearsal: never execute these candidate trajectories.
    int accepted=0;
    for(double yaw:{0.,M_PI/2,-M_PI/2,M_PI}) {
      try {
        auto s=scene(right_);probing_=true;
        if(std::abs(yaw)>1e-6) {
          auto rotation=path(right_,s,boxTarget(s->getCurrentState(),shelf_target_,yaw),.03,true);
          s->setCurrentState(rotation.getLastWayPoint());
        }
        auto inside=shelf_target_;inside.y()=shelf_front_+.03;
        auto entry=path(right_,s,boxTarget(s->getCurrentState(),inside),.03,true);
        ++accepted;
        RCLCPP_INFO(n_->get_logger(),"PRISM SHELF PROBE ACCEPTED: yaw=%.0f deg points=%zu; planning only, NOT executed",yaw*180/M_PI,entry.getWayPointCount());
      } catch(const std::exception & e) {
        RCLCPP_WARN(n_->get_logger(),"PRISM SHELF PROBE REJECTED: yaw=%.0f deg: %s; no insertion executed",yaw*180/M_PI,e.what());
      }
      probing_=false;held();
    }
    RCLCPP_INFO(n_->get_logger(),"PRISM SHELF PROBE COMPLETE: %d/4 paths accepted; gripper remains outside shelf; physical insertion NOT validated",accepted);
  }
  #include "prism_shelf_place.inc.hpp"
  void pickup() {
    auto & g=right_.group();right_.checkStartState("RIGHT PRISM START");hand_.command(false);
    const std::vector<double> ready{0,-.785,0,-2.356,0,1.571,.785};
    bool at_ready=false;
    const auto goReady=[&] {
      awaitLeftPark();
      g.setJointValueTarget(ready);
      right_.executePlan(fc::PlanOptions{},nullptr,[&](const fc::Group::Plan & plan){
        auto snapshot=scene(right_);checkPlan(right_,snapshot,plan,snapshot->getCurrentState());
        execute(right_,plan.trajectory,false);
      });
      right_.waitAt(nullptr);resting();at_ready=true;
    };
    // Optional: plan the free approach straight from where the previous shelf
    // task left the arm. The ready pose stays the fallback when that plan fails.
    if(direct_right_approach_) {
      RCLCPP_INFO(n_->get_logger(),"RIGHT DIRECT APPROACH: skipping ready; free approach planned from current posture");
      resting();
    } else goReady();
    // Plans and checks the free approach from the current state. With the
    // direct approach, a failure returns to ready once and plans again.
    const auto approachPlan=[&](const std::vector<double> & joints) {
      const auto attempt=[&] {
        // Shortest of several checked OMPL routes (see planCheckedRoute).
        fc::Group::Plan best;std::vector<double> durations;double best_s=-1.;
        std::string reason="Right free approach planning failed";
        for(int k=0;k<kFreeRouteCandidates;++k) {
          g.setStartStateToCurrentState();g.setJointValueTarget(joints);fc::Group::Plan plan;
          if(g.plan(plan)!=moveit::core::MoveItErrorCode::SUCCESS) continue;
          try {right_.adaptFreeSpeed(plan);auto inflated=scene(right_);checkPlan(right_,inflated,plan,inflated->getCurrentState());}
          catch(const std::exception & e) {reason=e.what();continue;}
          const double d=planSeconds(plan);durations.push_back(d);
          if(best_s<0 || d<best_s) {best=plan;best_s=d;}
        }
        require(best_s>=0,reason);
        logRouteChoice("right free approach",durations,best_s);
        return best;
      };
      if(at_ready) return attempt();
      // OMPL is randomised: retry the direct route before returning to ready.
      std::string reason;
      for(int i=0;i<3;++i) {
        try {return attempt();}
        catch(const std::exception & e) {reason=e.what();}
      }
      RCLCPP_WARN(n_->get_logger(),"RIGHT DIRECT APPROACH FALLBACK: %s (3 attempts); returning to ready first",reason.c_str());
      goReady();
      return attempt();
    };
    Pose pick,pre;bool moved=false;bool seed_tried=false;
    for(const Eigen::Vector3d direction:std::vector<Eigen::Vector3d>{-Eigen::Vector3d::UnitX(),-Eigen::Vector3d::UnitY(),Eigen::Vector3d::UnitX(),Eigen::Vector3d::UnitY()}) {
      width_=prism_test::sideGraspWidth(initial_,Eigen::Vector3d::UnitZ().cross(direction),dims_,cylinder_);
      pick=initial_;const auto q=fc::handFrame(direction,Eigen::Vector3d::UnitZ().cross(direction));
      pick.orientation.w=q.w();pick.orientation.x=q.x();pick.orientation.y=q.y();pick.orientation.z=q.z();
      pre=pick;pre.position.x-=.12*direction.x();pre.position.y-=.12*direction.y();
      bool carry_qualified=false;
      std::vector<std::vector<double>> searched_postures;
      // Best fully rehearsed posture that comes closer to a singularity than
      // min_sigma_. Used only when no better-conditioned posture qualifies.
      struct Fallback {std::vector<double> joints;std::array<double,5> route{};double sigma=-1.;} low_sigma;
      const auto feasible=[&](const Scene & base,const moveit::core::RobotState & st) {
        if(stage_!="pick" && carry_qualified) return false;
        if(searchMode()) {
          std::vector<double> joints;st.copyJointGroupPositions(names_.group,joints);
          for(const auto & previous:searched_postures) {
            double delta=0;for(size_t i=0;i<joints.size();++i) delta=std::max(delta,std::abs(previous[i]-joints[i]));
            if(delta<.01) return false;
          }
          if(searched_postures.size()>=8) return false;
          searched_postures.push_back(joints);
        }
        sigma_watch_.reset();
        prism_test::RehearsalScope rehearsal(geometry_rehearsal_);
        try {
          auto s=base->diff();s->setCurrentState(st);
          s->getAllowedCollisionMatrixNonConst().setEntry(object_id_,names_.left_finger,true);
          s->getAllowedCollisionMatrixNonConst().setEntry(object_id_,names_.right_finger,true);
          auto entry=path(right_,s,pick,entry_scale_);auto closed=entry.getLastWayPoint();
          closed.setVariablePosition(names_.finger_joint_prefix+"1",width_/2);closed.setVariablePosition(names_.finger_joint_prefix+"2",width_/2);closed.update();
          auto held_scene=s->diff();held_scene->setCurrentState(closed);
          moveit_msgs::msg::AttachedCollisionObject a;a.link_name=names_.tcp;a.touch_links={names_.left_finger,names_.right_finger};a.object.id=object_id_;a.object.operation=a.object.ADD;
          require(held_scene->processAttachedCollisionObjectMsg(a),"Right prism probe attachment failed");
          Pose up=pick;up.position.z+=.04;auto lift=path(right_,held_scene,up,lift_scale_);
          if(stage_!="pick") {
            auto carry=held_scene->diff();carry->setCurrentState(lift.getLastWayPoint());
            carry->getAllowedCollisionMatrixNonConst().setEntry(object_id_,"table_link",false);
            if(searchMode()) {
              bool found=false;
              const auto & tcp=carry->getCurrentState().getGlobalLinkTransform(names_.tcp);
              const auto direction=tcp.linear().col(2);
              const double aligned=std::remainder(M_PI/2-std::atan2(direction.y(),direction.x()),2*M_PI);
              std::vector<std::array<double,4>> profiles{{.7575,.10,.25,.65},{.8175,.10,.30,.65},{.7575,.05,.35,.72}};
              // Near-base column: descend farther forward to avoid the elbow
              // folding into the upper arm at the old y=.65/.72 staging points.
              if(target_col_==2) {
                profiles.insert(profiles.begin(),{.8175,.10,.30,.78});
                profiles.insert(profiles.begin(),{.7575,.10,.25,.78});
              }
              if(target_row_==4) {
                // Vary the descent line independently of the fixed seat pose.
                const std::array<double,4> lower{.7575,.10,.25,.74};
                // Prefer the tested cube approach for r4c1 and keep the
                // existing 0.78 m approach first for the r4c2 prism.
                if(target_col_==1) profiles.insert(profiles.begin(),lower);
                else profiles.push_back(lower);
                for(double y:{.77,.68,.63,.60,.57}) {
                  profiles.push_back({.7575,.10,.25,y});
                  profiles.push_back({.7775,.05,.30,y});
                }
              }
              if(cylinder_) {
                const auto nominal=profiles;
                for(auto & profile:profiles) profile[0]+=dims_.z()/2-.0175;
                profiles.insert(profiles.end(),nominal.begin(),nominal.end());
              }
              for(const auto & profile:profiles) {
                if(found) break;
                for(double yaw:{aligned,0.}) {
                  auto variant=carry->diff();
                  const double sigma_before=sigma_watch_.save();
                  try {
                    if(target_row_==4) {
                      searchRoute(carry->diff(),profile[0],profile[1],profile[2],profile[3],yaw,false,nullptr,true);
                    }
                    searchRoute(variant,profile[0],profile[1],profile[2],profile[3],yaw);
                    if(stage_=="shelf_place") probeShelfPlace(variant);
                    found=true;selected_route_={profile[0],profile[1],profile[2],profile[3],yaw};
                    std::vector<double> seed;st.copyJointGroupPositions(names_.group,seed);
                    std::string values;for(double q:seed) values+=std::to_string(q)+",";
                    RCLCPP_INFO(n_->get_logger(),"PRISM QUALIFIED PREGRASP JOINTS: %s",values.c_str());
                    RCLCPP_INFO(n_->get_logger(),"PRISM SHELF SEARCH QUALIFIED: height=%.4f turn=(%.2f,%.2f) front_y=%.2f yaw=%.0f width=%.0f mm; planning only; prism remains on table",profile[0],profile[1],profile[2],profile[3],yaw*180/M_PI,width_*1000);
                    break;
                  } catch(const std::exception & e) {
                    probing_=false;sigma_watch_.restore(sigma_before);
                    RCLCPP_WARN(n_->get_logger(),"PRISM SHELF SEARCH candidate rejected height=%.4f turn=(%.2f,%.2f) front_y=%.2f yaw=%.0f: %s",profile[0],profile[1],profile[2],profile[3],yaw*180/M_PI,e.what());
                  }
                }
              }
              require(found,"No full carry and insertion route for this pickup posture");
            } else shelfRoute(carry,false);
            const double sigma=sigma_watch_.min();
            if(sigma<min_sigma_) {
              RCLCPP_WARN(n_->get_logger(),"JACOBIAN POSTURE: min_sigma=%.4f below %.3f; trying a better-conditioned posture",sigma,min_sigma_);
              if(sigma>low_sigma.sigma) {st.copyJointGroupPositions(names_.group,low_sigma.joints);low_sigma.route=selected_route_;low_sigma.sigma=sigma;}
              return false;
            }
            RCLCPP_INFO(n_->get_logger(),"JACOBIAN POSTURE: min_sigma=%.4f accepted",sigma);
            {
              std::vector<double> q;st.copyJointGroupPositions(names_.group,q);
              std::ostringstream joints;joints<<std::setprecision(17);
              for(double value:q) joints<<' '<<value;
              RCLCPP_INFO(n_->get_logger(),"RIGHT PREGRASP SEED CANDIDATE: min_sigma=%.4f joints:%s",sigma,joints.str().c_str());
            }
            carry_qualified=true;
          }
          RCLCPP_INFO(n_->get_logger(),"RIGHT PRISM PREFLIGHT PASSED: width=%.0f mm entry=%zu lift=%zu",width_*1000,entry.getWayPointCount(),lift.getWayPointCount());return true;
        }catch(const std::exception & e){RCLCPP_WARN(n_->get_logger(),"RIGHT PRISM PREFLIGHT rejected: %s",e.what());return false;}
      };
      std::vector<fc::ArmMotion::IkPosture> postures;
      {
        // Seeds are IK starting points only: IK is solved again here and the
        // full rehearsal (feasible) still accepts or rejects the result.
        std::vector<std::vector<double>> seeds;
        if(!seed_tried && n_->has_parameter("pregrasp_seed")) {
          seed_tried=true;
          const auto seed=n_->get_parameter("pregrasp_seed").as_double_array();
          if(seed.size()==7 && std::all_of(seed.begin(),seed.end(),[](double v){return std::isfinite(v);})) seeds.push_back(seed);
        }
        const size_t parameter_seeds=seeds.size();
        if(stage_=="shelf_place" && direction.x()<-.99 && n_->has_parameter("default_pregrasp_seeds")) {
          // Default -x pickup seeds from config/pregrasp_seeds.yaml (right_default).
          const auto flat=n_->get_parameter("default_pregrasp_seeds").as_double_array();
          if(flat.size()%7==0 && std::all_of(flat.begin(),flat.end(),[](double v){return std::isfinite(v);}))
            for(size_t i=0;i<flat.size();i+=7) seeds.emplace_back(flat.begin()+i,flat.begin()+i+7);
        }
        auto base=scene(right_);const auto * group=base->getRobotModel()->getJointModelGroup(names_.group);
        Eigen::Isometry3d target=Eigen::Isometry3d::Identity();target.translation()=fc::point(pre);target.linear()=fc::rotation(pre).toRotationMatrix();
        for(size_t i=0;i<seeds.size() && postures.empty();++i) {
          auto state=base->getCurrentState();state.setJointGroupPositions(group,seeds[i]);state.update();
          const bool ok=state.setFromIK(group,target,names_.tcp,.15) && (state.update(),true) &&
            state.satisfiesBounds(group) && fc::ArmMotion::jointLimitMargin(state,group)>=prism_test::limits::kCandidateJointMargin &&
            !base->isStateColliding(state) && feasible(base,state);
          if(ok) {std::vector<double> q;state.copyJointGroupPositions(group,q);postures.push_back({q,0});}
          if(i<parameter_seeds)
            RCLCPP_INFO(n_->get_logger(),"RIGHT PREGRASP SEED %s",ok ? "ACCEPTED" : "REJECTED: running normal search");
        }
      }
      if(postures.empty()) {
        // Rank the IK postures with the cheap key-pose score, then rehearse
        // them best first; stop at the first carry-qualified posture.
        const auto candidates=right_.validIks(pre,prism_test::limits::kCandidateJointMargin,"RIGHT PRISM PICK");
        auto base=scene(right_);const auto * group=base->getRobotModel()->getJointModelGroup(names_.group);
        std::vector<Eigen::Isometry3d> keys;
        Pose up=pick;up.position.z+=.04;
        for(const Pose * key:{&pick,&up}) {
          Eigen::Isometry3d k=Eigen::Isometry3d::Identity();
          k.translation()=fc::point(*key);k.linear()=fc::rotation(*key).toRotationMatrix();keys.push_back(k);
        }
        std::vector<prism_test::posture_rank::Ranked> ranked;
        for(const auto & c:candidates) {
          auto st=base->getCurrentState();st.setJointGroupPositions(group,c.joints);st.update();
          ranked.push_back(prism_test::posture_rank::score(st,group,names_.tcp,keys,c.change));
        }
        prism_test::posture_rank::sort(ranked,min_sigma_);
        for(size_t i=0;i<ranked.size();++i)
          RCLCPP_INFO(n_->get_logger(),"RIGHT CANDIDATE RANK: %zu/%zu key_sigma=%.4f key_margin=%.4f rad change=%.2f rad",
            i+1,ranked.size(),ranked[i].sigma,ranked[i].margin,ranked[i].change);
        size_t rehearsed=0;
        for(const auto & r:ranked) {
          if(stage_!="pick" && carry_qualified) break;
          ++rehearsed;
          if(feasible(base,r.state)) {std::vector<double> q;r.state.copyJointGroupPositions(group,q);postures.push_back({q,r.change});}
        }
        RCLCPP_INFO(n_->get_logger(),"RIGHT CANDIDATE RANK: rehearsed %zu of %zu, qualified %zu",rehearsed,ranked.size(),postures.size());
      }
      // Ranked candidates exhausted: the original sampling search (up to 24 seeds).
      if(postures.empty()) postures=right_.validIks(pre,prism_test::limits::kCandidateJointMargin,"RIGHT PRISM PICK",feasible);
      if(postures.empty() && !low_sigma.joints.empty()) {
        // Every qualified posture came close to a singularity: keep the best of
        // them rather than failing the task, exactly as before this check.
        RCLCPP_WARN(n_->get_logger(),"JACOBIAN POSTURE FALLBACK: no posture reaches min_sigma=%.3f; using min_sigma=%.4f",
          min_sigma_,low_sigma.sigma);
        selected_route_=low_sigma.route;postures.push_back({low_sigma.joints,0});
      }
      if(stage_=="shelf_search" && !postures.empty()) return;
      if(!postures.empty()) awaitLeftPark();
      for(size_t k=0;k<std::min(postures.size(),fc::ArmMotion::kPostureTries);++k) {
        require(right_.scene().applyCollisionObject(object(initial_,.025)),"Could not inflate prism for free approach");
        try {
          auto plan=approachPlan(postures[k].joints);
          require(right_.scene().applyCollisionObject(object(initial_)),"Could not restore exact prism");
          moved=true;execute(right_,plan.trajectory,false,paired_.enabled());right_.waitAt(&pre,.001,.003);
          right_.setBoxCollisions({{names_.left_finger,true},{names_.right_finger,true}});
          auto entry=path(right_,scene(right_),pick,entry_scale_,false,false,false,false,/*grasp_entry=*/true);
          RCLCPP_INFO(n_->get_logger(),"GRASP ENTRY PLAN: scale=%.3f duration=%.3f sim s",entry_scale_,entry.getDuration());
          execute(right_,entry,false,paired_.enabled());right_.waitAt(&pick,.0005,.003);
          return;
        }catch(const std::exception & e) {
          right_.scene().applyCollisionObject(object(initial_));if(moved) throw;
          RCLCPP_WARN(n_->get_logger(),"RIGHT PRISM FREE APPROACH rejected: %s",e.what());
        }
      }
    }
    throw std::runtime_error("No qualified right prism pickup approach");
  }
public:
  explicit RightPick(rclcpp::Node::SharedPtr n):n_(n),box_(n,.04,.05),contacts_(n,names_,policy()),
    right_(n,names_,fc::MotionProfile{}),left_(n,left_names_,fc::MotionProfile{}),hand_(n) {
    if(!n->has_parameter("external_left_parking")) n->declare_parameter("external_left_parking",false);
    external_left_parking_=n->get_parameter("external_left_parking").as_bool();
    if(!n->has_parameter("waiting_left_object")) n->declare_parameter("waiting_left_object",std::string(""));
    waiting_left_object_=n->get_parameter("waiting_left_object").as_string();
    if(!n->has_parameter("return_after_clearance")) n->declare_parameter("return_after_clearance",false);
    return_after_clearance_=n->get_parameter("return_after_clearance").as_bool();
    plan_during_left_park_=n->has_parameter("plan_during_left_park") && n->get_parameter("plan_during_left_park").as_bool();
    if(n->has_parameter("retreat_joints_file")) retreat_joints_file_=n->get_parameter("retreat_joints_file").as_string();
    if(n->has_parameter("left_done_file")) left_done_file_=n->get_parameter("left_done_file").as_string();
    if(n->has_parameter("left_park_done_file")) left_park_done_file_=n->get_parameter("left_park_done_file").as_string();
    require(retreat_joints_file_.empty()==left_done_file_.empty(),"Early park needs both the retreat and the done file");
    if(n->has_parameter("left_park_target")) {
      left_park_target_=n->get_parameter("left_park_target").as_double_array();
      require(left_park_target_.size()==7 && std::all_of(left_park_target_.begin(),left_park_target_.end(),[](double v){return std::isfinite(v);}),
        "Invalid left park target");
      std::array<double,7> other{};std::copy(left_park_target_.begin(),left_park_target_.end(),other.begin());
      left_park_evidence_.acceptAlso(other);
    }
    require(!return_after_clearance_ || !waiting_left_object_.empty(),
      "Clearance return requires another left task");
    require(waiting_left_object_.empty() || (external_left_parking_ && waiting_left_object_!=object_id_),
      "Table clearance requires distinct right and waiting left objects");
    left_park_sub_=n->create_subscription<sensor_msgs::msg::JointState>("/joint_states",rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::JointState::ConstSharedPtr message) {
        std::array<double,7> q{},velocity{};
        for(size_t i=0;i<7;++i) {
          const auto name="left_fr3v2_joint"+std::to_string(i+1);
          auto it=std::find(message->name.begin(),message->name.end(),name);
          if(it==message->name.end()) return;
          const size_t index=std::distance(message->name.begin(),it);
          if(index>=message->position.size() || index>=message->velocity.size()) return;
          q[i]=message->position[index];velocity[i]=message->velocity[index];
        }
        const int64_t stamp=int64_t(message->header.stamp.sec)*1000000000+message->header.stamp.nanosec;
        if(solo_.enabled()) {
          std::array<double,7> right{};bool complete=true;
          for(size_t i=0;i<7 && complete;++i) {
            auto it=std::find(message->name.begin(),message->name.end(),"right_fr3v2_joint"+std::to_string(i+1));
            const size_t index=std::distance(message->name.begin(),it);
            complete=it!=message->name.end() && index<message->position.size();
            if(complete) right[i]=message->position[index];
          }
          if(complete) {
            std::lock_guard<std::mutex> history(right_history_mutex_);
            if(right_history_.empty() || stamp>right_history_.back().first) right_history_.push_back({stamp,right});
            while(right_history_.size()>2 && right_history_.back().first-right_history_.front().first>500000000) right_history_.pop_front();
          }
        }
        std::lock_guard<std::mutex> lock(left_park_mutex_);
        left_park_evidence_.observe(q,velocity,stamp,std::chrono::duration<double>(Wall::now().time_since_epoch()).count());
      });
    const auto p=n->get_parameter("place_center").as_double_array();require(p.size()==3,"Missing prism placement geometry");expected_={p[0],p[1],p[2]};
    surface_=n->get_parameter("place_surface").as_double();contacts_.setGazeboZOffset(.05);
    pipeline_=n->has_parameter("pipeline_carry") && n->get_parameter("pipeline_carry").as_bool();
    early_table_=n->has_parameter("early_table") && n->get_parameter("early_table").as_bool();
    require(!early_table_ || pipeline_,"Early table approach requires paired carry");
    require(!pipeline_ || paired_.enabled(),"Pipeline requires the paired executor");
    stage_=n->get_parameter("right_stage").as_string();require(stage_=="pick" || stage_=="shelf_hold" || stage_=="shelf_probe" || stage_=="shelf_search" || stage_=="shelf_entry" || stage_=="shelf_place","Invalid right prism stage");
    if(!n->has_parameter("reuse_checked_shelf_route")) n->declare_parameter("reuse_checked_shelf_route",false);
    reuse_checked_shelf_route_=n->get_parameter("reuse_checked_shelf_route").as_bool();
    if(!n_->has_parameter("faster_shelf_transit")) n_->declare_parameter("faster_shelf_transit",false);
    entry_scale_=prism_test::graspEntryScale(n_);
    lift_scale_=prism_test::pickLiftScale(n_);
    two_speed_entry_=prism_test::twoSpeedEntry(n_);
    if(!n_->has_parameter("direct_right_approach")) n_->declare_parameter("direct_right_approach",false);
    direct_right_approach_=n_->get_parameter("direct_right_approach").as_bool();
    geometry_rehearsal_=prism_test::geometryRehearsal(n_);
    if(!n_->has_parameter("null_space_fallback")) n_->declare_parameter("null_space_fallback",false);
    null_space_fallback_=n_->get_parameter("null_space_fallback").as_bool();
    plain_routes_first_=n_->has_parameter("plain_routes_first") && n_->get_parameter("plain_routes_first").as_bool();
    if(!n_->has_parameter("reduce_route_timing")) n_->declare_parameter("reduce_route_timing",false);
    reduce_route_timing_=n_->get_parameter("reduce_route_timing").as_bool();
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
    require(!object_timing_ || reduce_route_timing_,"object_limited_timing needs reduce_route_timing");
    if(object_timing_) RCLCPP_INFO(n_->get_logger(),"OBJECT LIMITED TIMING ENABLED: shelf transit legs; object v<=%.2f m/s w<=%.2f rad/s "
      "a<=%.2f m/s2 alpha<=%.2f rad/s2",object_limits_.v,object_limits_.w,object_limits_.a,object_limits_.alpha);
    reduce_turn_timing_=n_->has_parameter("reduce_turn_timing") && n_->get_parameter("reduce_turn_timing").as_bool();
    compact_routes_=n_->has_parameter("compact_route_buffers") && n_->get_parameter("compact_route_buffers").as_bool();
    min_sigma_=prism_test::jacobian::minSigmaParameter(n_);
    if(n_->has_parameter("faster_empty_retreat") && n_->get_parameter("faster_empty_retreat").as_bool())
      retreat_scale_=.045;
    carry_limits_.configure(n_);
    shelf_transit_scale_=(carry_limits_.customTransit() || prism_test::speedStage1(n_)) ? carry_limits_.transitScale() :
      (n_->get_parameter("faster_shelf_transit").as_bool() ? .045 : .03);
    RCLCPP_INFO(n_->get_logger(),"SHELF TRANSIT: scale=%.3f lift=0.030 insertion=0.030",shelf_transit_scale_);
    if(!n_->has_parameter("reduce_shelf_timing_points")) n_->declare_parameter("reduce_shelf_timing_points",false);
    reduce_shelf_timing_points_=n_->get_parameter("reduce_shelf_timing_points").as_bool();
    reduce_wrist_timing_=n_->has_parameter("reduce_wrist_timing") && n_->get_parameter("reduce_wrist_timing").as_bool();
    if(!n->has_parameter("object_shape")) n->declare_parameter("object_shape",std::string("cuboid"));
    const auto shape=n->get_parameter("object_shape").as_string();
    const auto dims=n->get_parameter("object_dimensions").as_double_array();
    cylinder_=shape=="cylinder";
    require(prism_test::isSupportedBox(shape,dims) ||
      (cylinder_ && (stage_=="pick" || searchMode()) && dims==std::vector<double>({.04,.04,.06})),
      "Unsupported right object geometry or stage");
    dims_=Eigen::Vector3d(dims[0],dims[1],dims[2]);
    if(!n->has_parameter("direct_cube")) n->declare_parameter("direct_cube",false);
    if(!n->has_parameter("direct_cylinder")) n->declare_parameter("direct_cylinder",false);
    if(!n->has_parameter("direct_prism")) n->declare_parameter("direct_prism",false);
    if(cylinder_) direct_label_="DIRECT CYLINDER IK";
    if(shape=="cuboid") direct_label_="DIRECT PRISM IK";
    if((shape=="cube" && n->get_parameter("direct_cube").as_bool()) ||
       (shape=="cuboid" && n->get_parameter("direct_prism").as_bool()) ||
       (cylinder_ && n->get_parameter("direct_cylinder").as_bool())) {
      const bool paired_direct=pipeline_ && n->has_parameter("paired_direct") &&
                               n->get_parameter("paired_direct").as_bool();
      direct_route_=stage_=="shelf_place" && (!paired_.enabled() || paired_direct) &&
        waiting_left_object_.empty();
      RCLCPP_INFO(n_->get_logger(),"%s: %s",directLabel(),direct_route_ ? "eligible" : "standard route (coordination or stage)");
    }
    const auto vector=[&](const char * name) {const auto a=n->get_parameter(name).as_double_array();require(a.size()==3,"Invalid right shelf geometry");return Eigen::Vector3d(a[0],a[1],a[2]);};
    table_center_=vector("carry_table_center");table_size_=vector("carry_table_size");travel_z_=vector("carry_target").z();
    shelf_target_=vector("right_shelf_target");shelf_front_=n->get_parameter("right_shelf_front_y").as_double();
    target_row_=n->get_parameter("target_row").as_int();target_col_=n->get_parameter("target_col").as_int();
    const auto env=n->get_parameter("carry_environment_boxes").as_double_array();require(!env.empty() && env.size()%6==0,"Invalid right carry environment");
    for(size_t i=0;i<env.size();i+=6) environment_.push_back({env[i],env[i+1],env[i+2],env[i+3],env[i+4],env[i+5]});
    contacts_.addSurface("TABLE","/placement/table_contacts","table_top_collision_pedestal",true);
    if(stage_=="shelf_place") {
      shelf_surface_=n_->get_parameter("right_shelf_surface").as_double();
      seat_goal_=shelf_target_;seat_goal_.y()=shelf_front_+.03;seat_goal_.z()=shelf_surface_+dims_.z()/2;
      int boards=0;for(const auto & b:environment_) if(b[1]>shelf_front_ && b[3]>.5 && b[4]>.3 && std::abs(b[2]+b[5]/2-shelf_surface_)<1e-6) {support_board_=b;++boards;}
      require(boards==1,"Selected shelf support board geometry ambiguous");
      fc::ContactPolicy p;p.support_collision=n_->get_parameter("right_support_collision").as_string();p.seat_allows_support_only=true;
      shelf_contacts_=std::make_unique<fc::ContactMonitor>(n_,names_,p);shelf_contacts_->setGazeboZOffset(.05);
      shelf_contacts_->addSurface("SHELF","/compartment/shelf2_contacts",p.support_collision,true);
    }

  }
  prism_test::VerificationWindows windows_;
  prism_test::CarryLimits carry_limits_;
  void run(bool parking_only=false) {
    windows_.configure(n_);
    RCLCPP_INFO(n_->get_logger(),"PRISM OBJECT BINDING: id=%s pose=%s contacts=%s",binding_.id.c_str(),binding_.pose_topic.c_str(),binding_.contact_topic.c_str());
    RCLCPP_INFO(n_->get_logger(),"RIGHT OBJECT PICK BASE: %s; %s %.0fx%.0fx%.0f mm; measured pose, friction grasp, no weld",
      FR3_CORE_REVISION,cylinder_ ? "CYLINDER" : "BOX",dims_.x()*1000,dims_.y()*1000,dims_.z()*1000);
    require(fc::waitForControllers(n_,{"arm_1_controller","arm_2_controller","right_gripper_controller","right_gripper_finger2_controller"},90s),"Right pickup controllers unavailable");
    right_.connect();left_.connect();
    right_.setCarryLinearLimit(.10);
    for(fc::ArmMotion * m:{&right_,&left_}) {
      m->group().setEndEffectorLink(m->tcp());m->group().setPoseReferenceFrame("world");m->group().setPlanningTime(10);m->group().setNumPlanningAttempts(3);
      prism_test::configureFreeMotion(n_,*m);
      require(m->group().startStateMonitor(15),"Right handoff state monitor unavailable");
    }
    // Early park: the checks below need the object released on the pedestal.
    std::vector<double> early_retreat;
    if(parking_only && !retreat_joints_file_.empty()) early_retreat=awaitRetreatJoints();
    require(right_.scene().getAttachedObjects({object_id_}).empty(),"Left prism still attached in planning scene");
    initial_=box_.stable();require((fc::point(initial_)-expected_).norm()<.003,"Physical prism not at verified placement location");
    const auto deadline=Wall::now()+5s;while(!support() && Wall::now()<deadline) std::this_thread::sleep_for(100ms);
    // Early park: the left actor is still releasing and verifies its own
    // contacts; the full check runs after the left task passed.
    if(early_retreat.empty()) resting();
    require(right_.scene().applyCollisionObject(object(initial_)),"Right exact prism scene update failed");
    right_.setBoxCollisions({{"table_link",true},{left_names_.left_finger,false},{left_names_.right_finger,false},{left_names_.hand,false},
      {names_.left_finger,false},{names_.right_finger,false},{names_.hand,false}});
    if(parking_only) {
      if(!early_retreat.empty()) parkLeftPreplanned(early_retreat);else parkLeft();
      verifyLeftParked();return;
    }
    if(!waiting_left_object_.empty()) {
      const auto observed=scene(right_);
      const auto & state=observed->getCurrentState();
      const auto *body=state.getAttachedBody(waiting_left_object_);
      require(body && body->getAttachedLinkName()==left_names_.tcp,"Missing waiting left prism attachment");
      state.copyJointGroupPositions(left_names_.group,waiting_left_joints_);
      state.copyJointGroupPositions(names_.group,clearance_start_joints_);
      require(waiting_left_joints_.size()==7,"Missing waiting left joints");
      left_.checkStartState("LEFT HOLD DURING TABLE CLEARANCE");
      RCLCPP_INFO(n_->get_logger(),"RIGHT TABLE CLEARANCE START: left prism remains attached and left arm stays stationary");
    } else if(external_left_parking_ && plan_during_left_park_) {
      right_.assumeJoints(left_names_.group,left_park_target_.empty() ?
        std::vector<double>(prism::LeftParkEvidence::target.begin(),prism::LeftParkEvidence::target.end()) : left_park_target_);
      RCLCPP_INFO(n_->get_logger(),"LEFT PARK OVERLAP: planning while the left arm parks; snapshots assume %s until the park is verified",
        left_park_target_.empty() ? "ready" : "the next left pregrasp (direct transit)");
    } else if(external_left_parking_) verifyLeftParked();else parkLeft();
    pickup();resting();
    if(stage_=="shelf_search") { RCLCPP_INFO(n_->get_logger(),"PRISM SHELF SEARCH COMPLETE: qualified full route; no right grasp or insertion executed");return;}
    RCLCPP_INFO(n_->get_logger(),"RIGHT PRISM CLOSE: projected width=%.0f mm",width_*1000);hand_.command(true,width_);
    const auto grasped=box_.stable();require((fc::point(grasped)-fc::point(initial_)).norm()<.002,"Prism moved excessively during right closure");
    require(contacts_.fingersFresh(1s),"Right two-finger contact not verified");
    const auto tcp=right_.group().getCurrentPose().pose;relative_=fc::rotation(tcp).inverse()*(fc::point(grasped)-fc::point(tcp));relative_q_=fc::rotation(tcp).inverse()*fc::rotation(grasped);
    require(right_.scene().applyCollisionObject(object(grasped)),"Right measured prism scene update failed");
    right_.group().attachObject(object_id_,names_.tcp,{names_.left_finger,names_.right_finger});
    const auto attach_end=Wall::now()+5s;
    while(right_.scene().getAttachedObjects({object_id_}).empty() && Wall::now()<attach_end) std::this_thread::sleep_for(100ms);
    require(!right_.scene().getAttachedObjects({object_id_}).empty(),"Right planning attachment unavailable");
    Pose up=tcp;up.position.z+=.04;
    auto lift_scene=scene(right_);
    auto lift=path(right_,lift_scene,up,lift_scale_);
    std::future<std::optional<TransitPreview>> pending;
    if(direct_route_ && n_->has_parameter("preview_transit") && n_->get_parameter("preview_transit").as_bool()) {
      try {
        lift_scene->setCurrentState(lift.getLastWayPoint());
        lift_scene->getAllowedCollisionMatrixNonConst().setEntry(object_id_,"table_link",false);
        pending=std::async(std::launch::async,[this,lift_scene]{return previewTransit(lift_scene);});
      } catch(const std::exception & e) {
        RCLCPP_INFO(n_->get_logger(),"TRANSIT PREVIEW FALLBACK: %s",e.what());
      }
    }
    RCLCPP_INFO(n_->get_logger(),"PICK LIFT PLAN: scale=%.3f duration=%.3f sim s",lift_scale_,lift.getDuration());
    execute(right_,lift,true,paired_.enabled());right_.waitAt(&up,.001,.003);
    const auto lifted=box_.stable();const double rise=lifted.position.z-initial_.position.z;
    require(std::abs(rise-.04)<.005 && (fc::point(lifted)-fc::point(initial_)).head<2>().norm()<.005,"Right physical prism did not follow 40 mm lift");
    right_.setBoxCollisions({{"table_link",false}});right_.checkStartState("RIGHT PRISM LIFTED");
    const auto start=n_->now();prism_test::SimDeadline clock_guard(n_->get_clock(),30.,30.);
    while((n_->now()-start).seconds()<windows_.hold) {require(rclcpp::ok(),"Right prism hold interrupted");clock_guard.check("Right prism hold clock timeout");held();std::this_thread::sleep_for(windows_.poll);}
    RCLCPP_INFO(n_->get_logger(),"PRISM RIGHT PICK HOLD PASSED: width=%.0f mm lift=%.3f mm hold=%.1f sim s max_drift=%.3f mm max_angle=%.3f deg; right gripper stays closed; inventory unchanged",width_*1000,rise*1000,windows_.hold,drift_*1000,angle_*180/M_PI);
    if(stage_=="pick") return;
    if(stage_=="shelf_entry" || stage_=="shelf_place") {
      transfer_=true;held();
      std::optional<TransitPreview> draft;
      if(pending.valid()) {
        const auto wait_start=Wall::now();
        while(pending.wait_for(windows_.poll)!=std::future_status::ready) {
          require(rclcpp::ok() && Wall::now()-wait_start<30s,"Transit preview timeout");
          held();
        }
        try {
          draft=pending.get();
          if(!draft) RCLCPP_INFO(n_->get_logger(),"TRANSIT PREVIEW FALLBACK: no screening candidate");
        } catch(const std::exception & e) {
          RCLCPP_INFO(n_->get_logger(),"TRANSIT PREVIEW FALLBACK: %s",e.what());
        }
        RCLCPP_INFO(n_->get_logger(),"TRANSIT PREVIEW WAIT: wall=%.3f s",
          std::chrono::duration<double>(Wall::now()-wait_start).count());
        held();
      }
      const auto & r=selected_route_;
      // The path validator enforces the complete oriented prism's 30 mm
      // shelf-front clearance; this is only a selected-route sanity check.
      require(r[0]>.7 && r[3]<shelf_front_-.03,"No qualified entry route selected");
      ShelfRoute saved;
      auto * route=reuse_checked_shelf_route_ ? &saved : nullptr;
      const auto recheck_start=Wall::now();
      bool direct=false;
      double turn_fraction=-1.;
      if(direct_route_) {
        // Keep the original qualified route until the measured, attached
        // object has passed the entire shortcut, insertion and placement probe.
        // Try one sweep, then split the wrist turn around a known clearance
        // point. Never send a screening path to the controller.
        struct AllowNullSpace {bool & flag;~AllowNullSpace(){flag=true;}} restore{null_space_allowed_};
        const int passes=plain_routes_first_ && null_space_fallback_ ? 2 : 1;
        for(int pass=0;pass<passes && !direct;++pass) {
        null_space_allowed_=passes==1 || pass==1;
        if(pass==1) RCLCPP_INFO(n_->get_logger(),"%s SECOND PASS: no plain route; null-space fallback allowed",directLabel());
        for(double fraction:{-1.,.5,.75,1.,.25,0.}) {
          // The left arm submits separate exit and carry goals. Keep both
          // rendezvous and remove only the unpaired stationary wrist turn.
          if(paired_.enabled() && fraction<0.) continue;
          held();
          auto snapshot=scene(right_);
          try {
            searchRoute(snapshot->diff(),r[0],r[1],r[2],r[3],r[4],false,nullptr,true,true,fraction);
            const auto * seed=draft && draft->fraction==fraction ? &*draft : nullptr;
            searchRoute(snapshot,r[0],r[1],r[2],r[3],r[4],false,&saved,false,true,fraction,false,seed);
            probeShelfPlace(snapshot);
            turn_fraction=fraction;
            direct=true;
            route=&saved;
            RCLCPP_INFO(n_->get_logger(),"%s QUALIFIED: turn_fraction=%.2f",directLabel(),fraction);
            break;
          } catch(const std::exception & e) {
            saved={};
            RCLCPP_INFO(n_->get_logger(),"%s REJECTED: turn_fraction=%.2f (%s)",directLabel(),fraction,e.what());
          }
        }
        }
        null_space_allowed_=true;
        if(!direct) RCLCPP_WARN(n_->get_logger(),"%s FALLBACK: use standard route",directLabel());
        held();
      }
      if(!direct) searchRoute(scene(right_),r[0],r[1],r[2],r[3],r[4],false,route);
      RCLCPP_INFO(n_->get_logger(),"RIGHT SHELF ROUTE RECHECK: wall=%.3f s",
        std::chrono::duration<double>(Wall::now()-recheck_start).count());
      searchRoute(scene(right_),r[0],r[1],r[2],r[3],r[4],true,route,false,direct,turn_fraction);
      if(direct) RCLCPP_INFO(n_->get_logger(),"%s EXECUTED",directLabel());
      const auto begin=n_->now();prism_test::SimDeadline clock_guard(n_->get_clock(),30.,30.);
      while((n_->now()-begin).seconds()<windows_.hold) {require(rclcpp::ok(),"Prism entry hold interrupted");clock_guard.check("Prism entry hold clock timeout");held();std::this_thread::sleep_for(windows_.poll);}
      auto target=shelf_target_;target.y()=shelf_front_+.03;
      const auto final=box_.stable();const double error=(fc::point(final)-target).norm();
      require(error<.003,"Prism entry endpoint physical error");
      if(unaligned_samples_) RCLCPP_INFO(n_->get_logger(),"ALIGNED DRIFT: %zu pose samples skipped (joint topic behind)",unaligned_samples_);
      RCLCPP_INFO(n_->get_logger(),"PRISM SHELF ENTRY HOLD PASSED: r%dc%d center_error=%.3f mm max_drift=%.3f mm max_angle=%.3f deg hold=%.1f sim s final=(%.5f,%.5f,%.5f); gripper closed; placement NOT performed; inventory unchanged",target_row_,target_col_,error*1000,drift_*1000,angle_*180/M_PI,windows_.hold,final.position.x,final.position.y,final.position.z);
      if(stage_=="shelf_place") {
        placeShelf();
        if(return_after_clearance_) returnAfterClearance();
      }
      return;
    }

    transfer_=true;held();shelfRoute(scene(right_),true);
    const auto hold_start=n_->now();prism_test::SimDeadline shelf_guard(n_->get_clock(),30.,30.);
    while((n_->now()-hold_start).seconds()<windows_.hold) {require(rclcpp::ok(),"Right shelf hold interrupted");shelf_guard.check("Right shelf hold clock timeout");held();std::this_thread::sleep_for(windows_.poll);}
    const auto final=box_.stable();const double error=(fc::point(final)-shelf_target_).norm();
    const double half_y=(fc::rotation(final).toRotationMatrix().row(1).cwiseAbs()*dims_)(0)/2;
    const double clearance=shelf_front_-final.position.y-half_y;
    require(error<.003 && clearance>.03 && std::isfinite(min_table_bottom_),"Right prism did not reach qualified shelf-front hold");
    RCLCPP_INFO(n_->get_logger(),"PRISM RIGHT SHELF HOLD PASSED: r%dc%d center_error=%.3f mm front_clearance=%.3f mm hold=%.1f sim s max_drift=%.3f mm max_angle=%.3f deg min_bottom_over_table=%.4f m final=(%.5f, %.5f, %.5f); gripper stays closed; inventory unchanged",
      target_row_,target_col_,error*1000,clearance*1000,windows_.hold,drift_*1000,angle_*180/M_PI,min_table_bottom_,final.position.x,final.position.y,final.position.z);
    if(stage_=="shelf_probe") probeInsertion();
  }
};

int main(int argc,char **argv) {
  rclcpp::init(argc,argv);int code=0;
  auto n=std::make_shared<rclcpp::Node>("prism_right_pick",rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  rclcpp::executors::MultiThreadedExecutor executor;executor.add_node(n);std::thread spin([&]{executor.spin();});
  std::unique_ptr<RightPick> test;
  try{test=std::make_unique<RightPick>(n);
#ifdef PRISM_LEFT_PARK_ACTOR
    test->run(true);
#else
    test->run();
#endif
  }
  catch(const std::exception &e){
#ifdef PRISM_LEFT_PARK_ACTOR
    RCLCPP_ERROR(n->get_logger(),"PRISM LEFT PARK FAILED: %s",e.what());
#else
    RCLCPP_ERROR(n->get_logger(),"PRISM RIGHT PICK TEST FAILED: %s",e.what());
#endif
    code=1;}
  executor.cancel();spin.join();test.reset();rclcpp::shutdown();return code;
}
