#include "fr3_cooperative_control/gripper.hpp"

#include <cmath>
#include <thread>

namespace fr3_cooperative_control
{
using namespace std::chrono_literals;

Gripper::Gripper(rclcpp::Node::SharedPtr node, const ArmNames & names)
: node_(std::move(node)), names_(names)
{
  joints_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) {
      std::lock_guard<std::mutex> lock(mutex_);
      for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
        for (size_t j = 0; j < 2; ++j) {
          if (msg->name[i] == names_.finger_joint_prefix + std::to_string(j + 1)) {
            fingers_[j] = msg->position[i];received_[j] = Wall::now();
            if (i < msg->effort.size()) {efforts_[j] = msg->effort[i];}
          }
        }
      }
    });
  clients_ = {
    rclcpp_action::create_client<Action>(
      node_, "/" + names_.side + "_gripper_controller/gripper_cmd"),
    rclcpp_action::create_client<Action>(
      node_, "/" + names_.side + "_gripper_finger2_controller/gripper_cmd")};
}

std::array<double, 4> Gripper::fingerState()
{
  std::lock_guard<std::mutex> lock(mutex_);
  return {fingers_[0], fingers_[1], efforts_[0], efforts_[1]};
}

bool Gripper::waitForServer(std::chrono::seconds timeout)
{
  const auto end = Wall::now() + timeout;
  for (auto & client : clients_) {
    const auto left = std::chrono::duration_cast<std::chrono::nanoseconds>(end - Wall::now());
    if (left.count() <= 0 || !client->wait_for_action_server(left)) {return false;}
  }
  return true;
}

void Gripper::command(double position, bool grasp)
{
  // Send both fingers' goals first so they close together, then collect both results.
  Action::Goal goal;goal.command.position = position;goal.command.max_effort = 20;
  std::array<rclcpp_action::ClientGoalHandle<Action>::SharedPtr, 2> handles;
  for (size_t i = 0; i < 2; ++i) {
    auto sent = clients_[i]->async_send_goal(goal);
    require(sent.wait_for(5s) == std::future_status::ready, "Gripper goal timed out");
    handles[i] = sent.get();require(static_cast<bool>(handles[i]), "Gripper goal rejected");
  }
  bool stalled = false;
  for (size_t i = 0; i < 2; ++i) {
    auto future = clients_[i]->async_get_result(handles[i]);
    if (future.wait_for(30s) != std::future_status::ready) {
      for (size_t j = 0; j < 2; ++j) {clients_[j]->async_cancel_goal(handles[j]);}
      throw std::runtime_error("Gripper result timed out");
    }
    const auto result = future.get();
    const bool stopped_by_box = grasp && result.result && result.result->stalled &&
      result.code == rclcpp_action::ResultCode::ABORTED;
    require(result.code == rclcpp_action::ResultCode::SUCCEEDED || stopped_by_box,
      "Gripper command failed");
    stalled = stalled || (result.result && result.result->stalled);
  }
  std::this_thread::sleep_for(500ms);
  std::lock_guard<std::mutex> lock(mutex_);
  for (size_t i = 0; i < 2; ++i) {
    require(Wall::now() - received_[i] < 1s, "Physical finger state stale");
    require(grasp ? fingers_[i] > 0.0185 && fingers_[i] < 0.022 :
      std::abs(fingers_[i] - position) < 0.001, "Physical finger opening unexpected");
  }
  RCLCPP_INFO(node_->get_logger(), "PHYSICAL FINGERS: %.4f / %.4f m stalled=%d",
    fingers_[0], fingers_[1], stalled);
}

}  // namespace fr3_cooperative_control
