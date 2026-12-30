// Offline qualification of our geometric Jacobian on the real FR3 duo model.
//  1. Equals MoveIt's getJacobian() in random postures of both arms.
//  2. Predicts the TCP motion of a small joint step (finite differences).
//  3. A nearly stretched elbow is worse conditioned than the ready posture.
//  4. analyse(): turning joint 1 alone gives the expected TCP speeds.
// Needs robot_description and robot_description_semantic parameters.
#include <cstdio>
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include "../src/jacobian_metrics.hpp"
namespace jac=prism_test::jacobian;
namespace {
void require(bool ok,const std::string & what) {if(!ok) throw std::runtime_error(what);}
}
int main(int argc,char **argv) {
  rclcpp::init(argc,argv);int code=0;
  auto node=std::make_shared<rclcpp::Node>("prism_jacobian_check",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  try {
    robot_model_loader::RobotModelLoader loader(node);auto model=loader.getModel();
    require(bool(model),"Robot model missing");
    const std::vector<double> ready{0,-.785,0,-2.356,0,1.571,.785};
    for(const std::string side:{"left","right"}) {
      const std::string group_name=side=="left" ? "arm_1" : "arm_2";
      const auto * group=model->getJointModelGroup(group_name);
      const auto * tcp=model->getLinkModel(side+"_fr3v2_hand_tcp");
      require(group && tcp && group->getActiveJointModels().size()==7,"Unexpected "+group_name+" model");
      moveit::core::RobotState state(model);state.setToDefaultValues();

      // 1. Same as MoveIt.
      double max_diff=0.;
      for(int i=0;i<500;++i) {
        state.setToRandomPositions(group);state.update();
        max_diff=std::max(max_diff,(jac::geometric(state,group,tcp)-jac::moveitWorld(state,group,tcp)).cwiseAbs().maxCoeff());
      }
      require(max_diff<1e-9,group_name+": differs from MoveIt by "+std::to_string(max_diff));

      // 2. Finite differences: J * dq predicts the TCP displacement and rotation.
      double max_fd=0.;
      for(int i=0;i<200;++i) {
        state.setToRandomPositions(group);state.update();
        const auto J=jac::geometric(state,group,tcp);
        const Eigen::Isometry3d before=state.getGlobalLinkTransform(tcp);
        std::vector<double> q;state.copyJointGroupPositions(group,q);
        Eigen::VectorXd dq=Eigen::VectorXd::Random(7)*1e-6;
        for(int j=0;j<7;++j) q[static_cast<size_t>(j)]+=dq(j);
        moveit::core::RobotState moved(state);moved.setJointGroupPositions(group,q);moved.update();
        const Eigen::Isometry3d after=moved.getGlobalLinkTransform(tcp);
        const Eigen::AngleAxisd turn(after.linear()*before.linear().transpose());
        Eigen::Matrix<double,6,1> measured;
        measured<<after.translation()-before.translation(),turn.angle()*turn.axis();
        max_fd=std::max(max_fd,(J*dq-measured).norm()/std::max(dq.norm(),1e-12));
      }
      require(max_fd<1e-4,group_name+": finite-difference error "+std::to_string(max_fd));

      // 3. Conditioning: ready posture vs. a nearly stretched elbow (joint 4 at its upper limit).
      state.setJointGroupPositions(group,ready);state.update();
      const auto good=jac::measures(jac::geometric(state,group,tcp));
      auto stretched=ready;stretched[3]=group->getActiveJointModels()[3]->getVariableBounds()[0].max_position_;
      state.setJointGroupPositions(group,stretched);state.update();
      const auto bad=jac::measures(jac::geometric(state,group,tcp));
      require(good.min_singular>bad.min_singular && good.manipulability>bad.manipulability,
        group_name+": stretched elbow is not worse conditioned");

      // 4. analyse(): only joint 1 turns at w rad/s.
      const double w=.2;
      state.setJointGroupPositions(group,ready);state.update();
      moveit_msgs::msg::RobotTrajectory traj;
      traj.joint_trajectory.joint_names=group->getActiveJointModelNames();
      for(int k=0;k<5;++k) {
        trajectory_msgs::msg::JointTrajectoryPoint p;
        p.positions=ready;p.positions[0]+=w*k*.1;
        p.velocities.assign(7,0.);p.velocities[0]=w;
        p.time_from_start=rclcpp::Duration::from_seconds(k*.1);
        traj.joint_trajectory.points.push_back(p);
      }
      const auto report=jac::analyse(state,group,tcp,traj);
      // Joint 1 turns about its world axis through its origin: v = w * radius.
      const auto * j1=dynamic_cast<const moveit::core::RevoluteJointModel *>(group->getActiveJointModels()[0]);
      const Eigen::Isometry3d & f1=state.getGlobalLinkTransform(j1->getChildLinkModel());
      const Eigen::Vector3d axis=f1.linear()*j1->getAxis();
      const Eigen::Vector3d r=state.getGlobalLinkTransform(tcp).translation()-f1.translation();
      const double radius=(r-axis.dot(r)*axis).norm();
      require(report.points==5 && report.has_velocities && std::abs(report.max_angular_speed-w)<1e-9 &&
        std::abs(report.max_linear_speed-w*radius)<1e-9,group_name+": analyse() TCP speeds wrong");

      // 5. SigmaWatch keeps the smallest value; restore() drops a rejected sub-candidate.
      jac::SigmaWatch watch;watch.reset();
      state.setJointGroupPositions(group,ready);state.update();
      watch.observe(state,group_name,tcp->getName());
      require(std::abs(watch.min()-good.min_singular)<1e-12,group_name+": SigmaWatch wrong first value");
      const double saved=watch.save();
      state.setJointGroupPositions(group,stretched);  // transforms left dirty on purpose
      watch.observe(state,group_name,tcp->getName());
      require(std::abs(watch.min()-bad.min_singular)<1e-12,group_name+": SigmaWatch missed lower value");
      watch.restore(saved);
      require(std::abs(watch.min()-good.min_singular)<1e-12,group_name+": SigmaWatch restore failed");
      require(bad.min_singular<jac::kDefaultMinSigma && good.min_singular>jac::kDefaultMinSigma,
        group_name+": default threshold does not separate ready and stretched postures");

      std::printf("%s: MoveIt diff=%.2e  finite-diff err=%.2e  ready: sigma_min=%.4f w=%.5f cond=%.1f  "
        "stretched: sigma_min=%.4f w=%.5f  joint1 at %.1f rad/s -> tcp %.3f m/s\n",
        group_name.c_str(),max_diff,max_fd,good.min_singular,good.manipulability,good.condition,
        bad.min_singular,bad.manipulability,w,report.max_linear_speed);
    }
    std::puts("JACOBIAN CHECK PASSED");
  } catch(const std::exception & e) {std::fprintf(stderr,"JACOBIAN CHECK FAILED: %s\n",e.what());code=1;}
  rclcpp::shutdown();return code;
}
