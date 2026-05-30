// Copyright 2026 Abdelrahman Eldesouky
// SPDX-License-Identifier: MIT

#include <rclcpp/rclcpp.hpp>
#include "local_planner/local_planner_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  try {
    auto node = std::make_shared<local_planner::LocalPlannerNode>();
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("local_planner_node"), "Fatal: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
