#pragma once

#include <moveit_msgs/action/execute_trajectory.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include "fr3_cooperative_control/arm_motion.hpp"
#include "sim_deadline.hpp"

namespace prism_test {
class QueueMotionClient {
public:
  using Action=moveit_msgs::action::ExecuteTrajectory;

  explicit QueueMotionClient(const rclcpp::Node::SharedPtr & node) : clock_(node->get_clock()) {
    if(!node->has_parameter("queue_motion_action"))
      node->declare_parameter("queue_motion_action",std::string{});
    const auto name=node->get_parameter("queue_motion_action").as_string();
    if(!name.empty()) client_=rclcpp_action::create_client<Action>(node,name);
  }

  bool enabled() const {return bool(client_);}
  void cancel() {
    if(client_) client_->async_cancel_all_goals();
  }

  moveit::core::MoveItErrorCode run(fr3_cooperative_control::Group & group,
    const moveit_msgs::msg::RobotTrajectory & trajectory)
  {
    using namespace std::chrono_literals;
    using fr3_cooperative_control::require;
    if(!client_) return group.execute(trajectory);
    require(client_->wait_for_action_server(15s),"Queue motion executor unavailable");
    Action::Goal request;
    request.trajectory=trajectory;
    // A paired request waits until the other arm submits its paired part.
    request.controller_names={"pair"};
    auto acceptance=client_->async_send_goal(request);
    require(acceptance.wait_for(5s)==std::future_status::ready,"Queue motion goal not acknowledged");
    auto goal=acceptance.get();
    require(bool(goal),"Queue motion goal rejected");
    auto result=client_->async_get_result(goal);
    // Includes waiting for the other arm, which is paced by the simulation.
    SimDeadline deadline(clock_,300.);
    while(result.wait_for(100ms)!=std::future_status::ready) {
      if(!rclcpp::ok()) throw std::runtime_error("Queue motion interrupted");
      if(const auto reason=deadline.expired();!reason.empty()) {
        client_->async_cancel_goal(goal);
        throw std::runtime_error("Queue motion goal timed out ("+reason+")");
      }
    }
    const auto outcome=result.get();
    require(outcome.code==rclcpp_action::ResultCode::SUCCEEDED && bool(outcome.result),
            "Queue motion executor stopped or rejected the trajectory");
    return moveit::core::MoveItErrorCode(outcome.result->error_code);
  }
private:
  rclcpp::Clock::SharedPtr clock_;
  rclcpp_action::Client<Action>::SharedPtr client_;
};
}
