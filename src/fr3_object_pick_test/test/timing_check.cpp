// Offline qualification of the actual alternative timing implementation.
#include <cstdio>
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include "../src/checked_timing.hpp"
#include "../src/prism_grasp_geometry.hpp"
namespace fc=fr3_cooperative_control;
int main(int argc,char **argv) {
  rclcpp::init(argc,argv);int code=0;
  auto node=std::make_shared<rclcpp::Node>("prism_timing_check",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  try {
    fc::Pose box;box.orientation.w=1;
    fc::require(prism_test::sideGraspWidth(box,Eigen::Vector3d::UnitX())==.06 &&
      prism_test::sideGraspWidth(box,Eigen::Vector3d::UnitY())==.04,"Unrotated prism widths wrong");
    const auto rotated=Eigen::Quaterniond(Eigen::AngleAxisd(-M_PI/2,Eigen::Vector3d::UnitZ()));
    box.orientation.w=rotated.w();box.orientation.z=rotated.z();
    fc::require(prism_test::sideGraspWidth(box,Eigen::Vector3d::UnitX())==.04 &&
      prism_test::sideGraspWidth(box,-Eigen::Vector3d::UnitY())==.06,"Rotated prism widths wrong");
    const auto diagonal=Eigen::Quaterniond(Eigen::AngleAxisd(M_PI/4,Eigen::Vector3d::UnitZ()));
    box.orientation.w=diagonal.w();box.orientation.z=diagonal.z();bool refused=false;
    try{prism_test::sideGraspWidth(box,Eigen::Vector3d::UnitX());}catch(const std::runtime_error &){refused=true;}
    fc::require(refused,"Oblique prism grasp incorrectly qualified");
    robot_model_loader::RobotModelLoader loader(node);auto model=loader.getModel();
    fc::require(bool(model),"Robot model missing");planning_scene::PlanningScene scene(model);
    auto & state=scene.getCurrentStateNonConst();state.setToDefaultValues();
    const std::vector<double> ready{0,-.785,0,-2.356,0,1.571,.785};
    state.setJointGroupPositions("arm_1",ready);state.setJointGroupPositions("arm_2",ready);state.update();
    fc::ArmNames names("left");fc::ArmMotion motion(node,names,fc::MotionProfile{});
    const auto * group=model->getJointModelGroup(names.group);
    const Eigen::Isometry3d start=state.getGlobalLinkTransform(names.tcp);
    fc::Pose end;end.position.x=start.translation().x();end.position.y=start.translation().y();end.position.z=start.translation().z()+.02;
    const Eigen::Quaterniond q(start.rotation());end.orientation.w=q.w();end.orientation.x=q.x();end.orientation.y=q.y();end.orientation.z=q.z();
    std::vector<moveit::core::RobotStatePtr> points;
    fc::require(motion.checkedFinePath(scene,state,end,points,.05,true),"Test path rejected");
    robot_trajectory::RobotTrajectory raw(model,names.group);
    for(const auto & p:points) raw.addSuffixWayPoint(*p,0);
    const auto validate=[&](const moveit::core::RobotState & p) {
      fc::require(p.satisfiesBounds(group) && fc::ArmMotion::jointLimitMargin(p,group)>=.05 &&
        !scene.isStateColliding(p,names.group),"Unsafe test path");
    };
    auto timed=prism_test::checkedTiming(raw,names.tcp,.03,validate);
    fc::require(timed.getWayPointCount()>1 && timed.getDuration()>0,"Empty timing");
    for(const auto & name:group->getVariableNames()) {
      fc::require(timed.getFirstWayPoint().getVariablePosition(name)==raw.getFirstWayPoint().getVariablePosition(name) &&
        timed.getLastWayPoint().getVariablePosition(name)==raw.getLastWayPoint().getVariablePosition(name),"Changed endpoints");
      for(size_t i=0;i<timed.getWayPointCount();++i) {
        const auto & p=timed.getWayPoint(i);
        fc::require(p.getVariableVelocity(name)==0 && p.getVariableAcceleration(name)==0,"Nonzero endpoint derivatives");
        if(i==0) continue;
        const double dt=timed.getWayPointDurationFromPrevious(i);
        const double delta=std::abs(p.getVariablePosition(name)-timed.getWayPoint(i-1).getVariablePosition(name));
        const auto & b=model->getVariableBounds(name);
        fc::require(std::isfinite(dt) && dt>0 && 1.875*delta/dt<=b.max_velocity_*.03+1e-12 &&
          5.773502691896258*delta/(dt*dt)<=b.max_acceleration_*.03+1e-12,"Quintic derivative limits exceeded");
      }
    }
    const auto rejects=[](const std::function<void()> & fn) {
      bool caught=false;try{fn();}catch(const std::runtime_error &){caught=true;}
      fc::require(caught,"Unsafe timing was accepted");
    };
    rejects([&]{prism_test::checkedTiming(raw,names.tcp,0,validate);});
    robot_trajectory::RobotTrajectory zero(model,names.group);
    zero.addSuffixWayPoint(raw.getFirstWayPoint(),0);zero.addSuffixWayPoint(raw.getFirstWayPoint(),0);
    rejects([&]{prism_test::checkedTiming(zero,names.tcp,.03,validate);});
    // Endpoints remain allowed but a narrow forbidden interior interval must reject.
    rejects([&]{prism_test::checkedTiming(raw,names.tcp,.03,[&](const moveit::core::RobotState & p){
      validate(p);const double z=p.getGlobalLinkTransform(names.tcp).translation().z()-start.translation().z();
      fc::require(!(z>.009 && z<.011),"Interior obstruction");
    });});
    moveit_msgs::msg::CollisionObject obstacle;obstacle.id="timing_obstacle";obstacle.header.frame_id=model->getModelFrame();
    obstacle.operation=obstacle.ADD;shape_msgs::msg::SolidPrimitive shape;shape.type=shape.BOX;shape.dimensions={.1,.1,.1};
    auto pose=end;pose.position.z-=.02;obstacle.primitives={shape};obstacle.primitive_poses={pose};
    fc::require(scene.processCollisionObjectMsg(obstacle),"Could not create collision fixture");
    rejects([&]{prism_test::checkedTiming(raw,names.tcp,.03,validate);});
    std::printf("PRISM TIMING CHECK PASSED: exact endpoints, bounded quintic derivatives, zero-length/scale rejection, interior obstruction and real scene collision rejection\n");
  }catch(const std::exception & e){std::fprintf(stderr,"PRISM TIMING CHECK FAILED: %s\n",e.what());code=1;}
  rclcpp::shutdown();return code;
}
