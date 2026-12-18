#pragma once
#include <regex>
#include <stdexcept>
#include <string>
#include <rclcpp/rclcpp.hpp>

namespace fr3_cooperative_control {
struct ObjectBinding {
  std::string id="target_box";
  std::string pose_topic="/target_box/pose";
  std::string contact_topic="/placement/box_contacts";
  bool matches(const std::string & collision) const {
    return collision.rfind(id+"::",0)==0;
  }
};

inline ObjectBinding makeObjectBinding(const std::string & id="target_box",
    const std::string & pose="",const std::string & contacts="") {
  if(!std::regex_match(id,std::regex("[A-Za-z][A-Za-z0-9_]{0,63}")) || id=="fr3_duo_gazebo")
    throw std::invalid_argument("Invalid or reserved object_id");
  ObjectBinding b;b.id=id;
  if(id!="target_box") {b.pose_topic="/objects/"+id+"/pose";b.contact_topic="/objects/"+id+"/contacts";}
  if(!pose.empty()) b.pose_topic=pose;
  if(!contacts.empty()) b.contact_topic=contacts;
  const std::regex topic("(/[A-Za-z_][A-Za-z0-9_]*)+");
  if(!std::regex_match(b.pose_topic,topic) || !std::regex_match(b.contact_topic,topic) || b.pose_topic==b.contact_topic)
    throw std::invalid_argument("Object topics must be distinct absolute ROS topic names");
  return b;
}

inline ObjectBinding objectBindingFromNode(const rclcpp::Node::SharedPtr & node) {
  return makeObjectBinding(node->get_parameter_or<std::string>("object_id","target_box"),
    node->get_parameter_or<std::string>("object_pose_topic",""),
    node->get_parameter_or<std::string>("object_contact_topic",""));
}
}  // namespace fr3_cooperative_control
