#pragma once

#include <chrono>
#include <rclcpp/rclcpp.hpp>

namespace prism_test {
struct VerificationWindows {
  double hold = 3.0;
  double support = 1.0;
  std::chrono::milliseconds poll{100};

  void configure(const rclcpp::Node::SharedPtr & node) {
    if (!node->has_parameter("fast_verify"))
      node->declare_parameter("fast_verify", false);
    const bool fast = node->get_parameter("fast_verify").as_bool();
    hold = fast ? 0.6 : 3.0;
    support = fast ? 0.3 : 1.0;
    poll = std::chrono::milliseconds(fast ? 20 : 100);
    RCLCPP_INFO(node->get_logger(), "VERIFY WINDOWS: mode=%s hold=%.1f support=%.1f sim s",
                fast ? "fast" : "full", hold, support);
  }
};
}
