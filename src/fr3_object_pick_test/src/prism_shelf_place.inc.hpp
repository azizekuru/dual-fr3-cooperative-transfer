// RightPick member functions: exact prism seating and verified physical release.
  double shelfTilt(const Pose & p) {
    return std::acos(std::clamp(fc::rotation(p).toRotationMatrix()(2,2),-1.,1.));
  }
  bool shelfSupported() {
    const auto a=shelf_contacts_->support(),b=shelf_contacts_->surfaceBox("SHELF");
    const auto now=Wall::now();const auto sim=n_->now().nanoseconds();
    return a.seen && b.seen && now-a.wall<1s && now-b.wall<1s &&
      sim>=a.sim && sim-a.sim<250000000 && sim>=b.sim && sim-b.sim<250000000;
  }
  void releasedSample() {
    safe();const auto p=box_.fresh();
    release_slip_=std::max(release_slip_,(fc::point(p)-fc::point(release_ref_)).norm());
    require(shelfSupported() && release_slip_<.002 &&
      (fc::point(p)-seat_goal_).head<2>().norm()<.003 &&
      std::abs(p.position.z-seat_goal_.z())<.001 && shelfTilt(p)<.01745 &&
      bottom(p)>=shelf_surface_-.0003,"Released shelf prism moved or lost support");
  }
  void shelfSupportWindow(double seconds) {
    const auto start=n_->now();prism_test::SimDeadline clock_guard(n_->get_clock(),30.,30.);
    while((n_->now()-start).seconds()<seconds) {
      require(rclcpp::ok(),"Shelf support interrupted");clock_guard.check("Shelf support clock timeout");
      safe();const auto p=box_.fresh();
      require(shelfSupported() && std::abs(bottom(p)-shelf_surface_)<.0003 &&
        shelfTilt(p)<.00873 && (fc::point(p)-seat_goal_).head<2>().norm()<.003,
        "Selected shelf support not continuously verified by both sensors");
      if(released_) releasedSample();
      std::this_thread::sleep_for(windows_.poll);
    }
    RCLCPP_INFO(n_->get_logger(),"PRISM SHELF SUPPORT VERIFIED: %.1f sim s gap=%.4f mm",seconds,(bottom(box_.fresh())-shelf_surface_)*1000);
  }
  void syncShelfAttachment(const Pose & p) {
    const auto tcp=right_.group().getCurrentPose().pose;
    moveit_msgs::msg::AttachedCollisionObject a;a.link_name=names_.tcp;
    a.touch_links={names_.left_finger,names_.right_finger};a.object=object(p);
    a.object.header.frame_id=names_.tcp;
    const auto q=fc::rotation(tcp).inverse()*fc::rotation(p);
    const Eigen::Vector3d delta=fc::rotation(tcp).inverse()*(fc::point(p)-fc::point(tcp));
    Pose relative;relative.position.x=delta.x();relative.position.y=delta.y();relative.position.z=delta.z();
    relative.orientation.w=q.w();relative.orientation.x=q.x();relative.orientation.y=q.y();relative.orientation.z=q.z();
    a.object.primitive_poses={relative};
    require(right_.scene().applyAttachedCollisionObject(a),"Could not synchronize shelf prism attachment");
  }
  void probeShelfPlace(const Scene & s) {
    // Only checked: placeShelf() plans and times the executed descent itself.
    prism_test::RehearsalScope rehearsal(geometry_rehearsal_);
    require(bool(shelf_contacts_),"Missing shelf placement monitor");
    seating_=true;
    try {
      s->getAllowedCollisionMatrixNonConst().setEntry(object_id_,"shelf_2_link",true);
      auto pressed=seat_goal_;pressed.z()-=.0001;
      auto down=path(right_,s,boxTarget(s->getCurrentState(),pressed),.01,true);
      s->setCurrentState(down.getLastWayPoint());
      const auto tf=s->getCurrentState().getAttachedBody(object_id_)->getGlobalCollisionBodyTransforms().front();
      moveit_msgs::msg::AttachedCollisionObject detach;detach.link_name=names_.tcp;
      detach.object.id=object_id_;detach.object.operation=detach.object.REMOVE;
      require(s->processAttachedCollisionObjectMsg(detach),"Shelf probe detachment failed");
      Pose p;const Eigen::Quaterniond q(tf.rotation());
      p.orientation.w=q.w();p.orientation.x=q.x();p.orientation.y=q.y();p.orientation.z=q.z();
      p.position.x=seat_goal_.x();p.position.y=seat_goal_.y();p.position.z=seat_goal_.z();
      require(s->processCollisionObjectMsg(object(p)),"Shelf probe world prism failed");
      auto open=s->getCurrentState();
      for(int i=0;i<=24;++i) {
        const double finger=width_/2+(.04-width_/2)*i/24.;
        open.setVariablePosition(names_.finger_joint_prefix+"1",finger);
        open.setVariablePosition(names_.finger_joint_prefix+"2",finger);open.update();
        validate(s,open,names_);
      }
      s->setCurrentState(open);const auto & tcp=open.getGlobalLinkTransform(names_.tcp);
      Pose out;const Eigen::Quaterniond hand(tcp.rotation());
      const Eigen::Vector3d center=tcp.translation()-.12*tcp.linear().col(2);
      out.position.x=center.x();out.position.y=center.y();out.position.z=center.z();
      out.orientation.w=hand.w();out.orientation.x=hand.x();out.orientation.y=hand.y();out.orientation.z=hand.z();
      auto retreat=path(right_,s,out,retreat_scale_);
      RCLCPP_INFO(n_->get_logger(),"PRISM SHELF PLACE PREFLIGHT PASSED: descent=%zu retreat=%zu; opening swept and full robot collisions checked",down.getWayPointCount(),retreat.getWayPointCount());
      seating_=false;
    } catch(...) {seating_=false;throw;}
  }
  void placeShelf() {
    probeShelfPlace(scene(right_));
    const auto before=box_.stable();require(shelfTilt(before)<.00873,"Prism tilted before shelf descent");
    seating_=true;contacts_.setCarrying(false);shelf_contacts_->setSeating(true);
    right_.setBoxCollisions({{"shelf_2_link",true}});syncShelfAttachment(before);
    auto low=seat_goal_;low.z()+=.002;
    auto s=scene(right_);auto goal=boxTarget(s->getCurrentState(),low);
    auto down=path(right_,s,goal,.015,true);execute(right_,down,true,early_table_);right_.waitAt(&goal,.0002,.0015);
    const auto squeezed=box_.fresh();hand_.command(true,width_,width_/2-.0002);
    const auto relaxed=box_.stable();
    require((fc::point(relaxed)-fc::point(squeezed)).norm()<.003 && bottom(relaxed)>=shelf_surface_-.0003,"Prism shifted during shelf grip relaxation");
    syncShelfAttachment(relaxed);
    bool seated=false;
    for(int i=0;i<12;++i) {
      const auto p=box_.stable();const double gap=bottom(p)-shelf_surface_;
      require(gap>=-.0003 && shelfTilt(p)<.00873,"Shelf seating penetration/tilt too large");
      const bool contact=shelfSupported();
      RCLCPP_INFO(n_->get_logger(),"PRISM SHELF SEAT step=%d gap=%.4f mm support=%d",i,gap*1000,contact);
      if(contact && gap<=.00005) {seated=true;break;}
      require(gap>-.0001,"Shelf sensor support missing at bounded contact depth");
      goal=right_.group().getCurrentPose().pose;
      goal.position.z-=prism_test::measuredSeatStep(n_,gap,i==0,contact);
      auto leg=path(right_,scene(right_),goal,.01,true);execute(right_,leg,true);right_.waitAt(&goal,.00015,.0015);
    }
    require(seated,"Shelf support not established; gripper remains closed");shelfSupportWindow(windows_.support);
    release_ref_=box_.fresh();released_=true;
    RCLCPP_INFO(n_->get_logger(),"PRISM SHELF OPEN: selected board verified, two-step opening");
    hand_.command(false,width_,width_/2+.001);shelfSupportWindow(windows_.support);hand_.command(false,width_);
    shelf_contacts_->setCarrying(false);seating_=false;
    right_.detachBox();const auto p=box_.stable();
    require(right_.scene().applyCollisionObject(object(p)),"Could not restore released shelf prism");shelfSupportWindow(windows_.support);
    goal=right_.group().getCurrentPose().pose;const Eigen::Vector3d out=-.12*(fc::rotation(goal)*Eigen::Vector3d::UnitZ());
    goal.position.x+=out.x();goal.position.y+=out.y();goal.position.z+=out.z();
    auto retreat=path(right_,scene(right_),goal,retreat_scale_);
    RCLCPP_INFO(n_->get_logger(),"EMPTY RETREAT PLAN: scale=%.3f duration=%.3f sim s",retreat_scale_,retreat.getDuration());
    RCLCPP_INFO(n_->get_logger(),"SHELF RELEASE VERIFIED FOR GATE: %s",object_id_.c_str());
    execute(right_,retreat,false,early_table_);right_.waitAt(&goal,.001,.003);
    right_.setBoxCollisions({{names_.left_finger,false},{names_.right_finger,false}});right_.checkStartState("PRISM SHELF RELEASED");
    shelfSupportWindow(windows_.hold);const auto final=box_.fresh();
    RCLCPP_INFO(n_->get_logger(),"PRISM SHELF PLACE PASSED: r%dc%d xy_error=%.3f mm release_slip=%.3f mm tilt=%.3f deg bottom_gap=%.4f mm final=(%.5f,%.5f,%.5f); gripper open and withdrawn; inventory unchanged",target_row_,target_col_,(fc::point(final)-seat_goal_).head<2>().norm()*1000,release_slip_*1000,shelfTilt(final)*180/M_PI,(bottom(final)-shelf_surface_)*1000,final.position.x,final.position.y,final.position.z);
  }
