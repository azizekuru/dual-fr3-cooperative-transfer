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
    // Short checks (opt-in, FR3_SHORT_CHECKS=1): half of the fast windows.
    // Grip, drift and contact are also watched during every motion.
    if (!node->has_parameter("short_checks"))
      node->declare_parameter("short_checks", false);
    const bool short_checks = fast && node->get_parameter("short_checks").as_bool();
    hold = short_checks ? 0.3 : fast ? 0.6 : 3.0;
    support = short_checks ? 0.15 : fast ? 0.3 : 1.0;
    poll = std::chrono::milliseconds(fast ? 20 : 100);
    RCLCPP_INFO(node->get_logger(), "VERIFY WINDOWS: mode=%s hold=%.2f support=%.2f sim s",
                short_checks ? "short" : fast ? "fast" : "full", hold, support);
  }
};
}
