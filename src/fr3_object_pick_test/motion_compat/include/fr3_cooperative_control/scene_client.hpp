#pragma once

#include <algorithm>
#include <chrono>
#include <functional>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/planning_scene.hpp>
#include <moveit_msgs/msg/planning_scene_components.hpp>
#include <moveit_msgs/srv/apply_planning_scene.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <rclcpp/rclcpp.hpp>

namespace fr3_cooperative_control
{

// Same calls as MoveIt's PlanningSceneInterface, with a bounded wait.
// PlanningSceneInterface waits without a limit for move_group's answer, so a
// response lost under load hangs the caller forever. Here every request waits
// at most kWait and is sent again up to kAttempts times; a write repeated after
// a lost answer is accepted when the scene already shows its effect. The node
// must be spun by an executor on another thread.
class SceneClient
{
public:
  explicit SceneClient(rclcpp::Node::SharedPtr node)
  : node_(std::move(node)),
    get_(node_->create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene")),
    apply_(node_->create_client<moveit_msgs::srv::ApplyPlanningScene>("/apply_planning_scene")) {}

  std::map<std::string, moveit_msgs::msg::AttachedCollisionObject> getAttachedObjects(
    const std::vector<std::string> & ids = {})
  {
    std::map<std::string, moveit_msgs::msg::AttachedCollisionObject> result;
    for (const auto & a : query(Components::ROBOT_STATE_ATTACHED_OBJECTS).robot_state.attached_collision_objects) {
      if (ids.empty() || std::find(ids.begin(), ids.end(), a.object.id) != ids.end()) {result[a.object.id] = a;}
    }
    return result;
  }

  bool applyCollisionObject(const moveit_msgs::msg::CollisionObject & object)
  {
    moveit_msgs::msg::PlanningScene diff;diff.is_diff = true;diff.robot_state.is_diff = true;
    diff.world.collision_objects = {object};
    return apply(diff, [this, object] {
        const auto names = query(Components::WORLD_OBJECT_NAMES).world.collision_objects;
        const bool present = std::any_of(names.begin(), names.end(),
          [&object](const auto & o) {return o.id == object.id;});
        return object.operation == object.REMOVE ? !present : present;
      });
  }

  bool applyAttachedCollisionObject(const moveit_msgs::msg::AttachedCollisionObject & attached)
  {
    moveit_msgs::msg::PlanningScene diff;diff.is_diff = true;diff.robot_state.is_diff = true;
    diff.robot_state.attached_collision_objects = {attached};
    return apply(diff, [this, attached] {
        const auto current = getAttachedObjects({attached.object.id});
        if (attached.object.operation == attached.object.REMOVE) {return current.empty();}
        return !current.empty() && current.begin()->second.link_name == attached.link_name;
      });
  }

  bool applyPlanningScene(const moveit_msgs::msg::PlanningScene & scene) {return apply(scene, nullptr);}

private:
  using Components = moveit_msgs::msg::PlanningSceneComponents;
  static constexpr int kAttempts = 3;
  static constexpr std::chrono::seconds kWait{5};

  template<typename Client, typename Request>
  typename Client::element_type::SharedResponse call(Client & client, const Request & request, const char * what)
  {
    if (!client->wait_for_service(std::chrono::seconds(10))) {
      throw std::runtime_error(std::string("Planning scene service unavailable: ") + what);
    }
    for (int attempt = 1; attempt <= kAttempts; ++attempt) {
      auto future = client->async_send_request(request);
      if (future.wait_for(kWait) == std::future_status::ready) {return future.get();}
      client->remove_pending_request(future);
      RCLCPP_WARN(node_->get_logger(), "SCENE SERVICE RETRY: %s got no answer within %lld s (attempt %d/%d)",
        what, static_cast<long long>(kWait.count()), attempt, kAttempts);
    }
    throw std::runtime_error(std::string("Planning scene service gave no answer: ") + what);
  }

  moveit_msgs::msg::PlanningScene query(uint32_t components)
  {
    auto request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
    request->components.components = components;
    return call(get_, request, "get_planning_scene")->scene;
  }

  // A repeated write after a lost answer may be refused (for example removing
  // an object that the lost request already removed); then the scene decides.
  bool apply(const moveit_msgs::msg::PlanningScene & scene, const std::function<bool()> & effect_visible)
  {
    auto request = std::make_shared<moveit_msgs::srv::ApplyPlanningScene::Request>();
    request->scene = scene;
    if (!apply_->wait_for_service(std::chrono::seconds(10))) {
      throw std::runtime_error("Planning scene service unavailable: apply_planning_scene");
    }
    for (int attempt = 1; attempt <= kAttempts; ++attempt) {
      auto future = apply_->async_send_request(request);
      if (future.wait_for(kWait) == std::future_status::ready) {
        const bool success = future.get()->success;
        if (success || attempt == 1 || !effect_visible) {return success;}
        return effect_visible();
      }
      apply_->remove_pending_request(future);
      RCLCPP_WARN(node_->get_logger(), "SCENE SERVICE RETRY: apply_planning_scene got no answer within %lld s (attempt %d/%d)",
        static_cast<long long>(kWait.count()), attempt, kAttempts);
    }
    throw std::runtime_error("Planning scene service gave no answer: apply_planning_scene");
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedPtr get_;
  rclcpp::Client<moveit_msgs::srv::ApplyPlanningScene>::SharedPtr apply_;
};

}  // namespace fr3_cooperative_control
