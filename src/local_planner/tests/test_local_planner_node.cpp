// Copyright 2026 Abdelrahman Eldesouky
// SPDX-License-Identifier: MIT

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <optional>
#include <thread>

#include <nav_msgs/msg/odometry.hpp>
#include <planning_msgs/msg/route.hpp>
#include <planning_msgs/msg/trajectory.hpp>
#include <rclcpp/rclcpp.hpp>
#include "local_planner/local_planner_node.hpp"

namespace
{

// A straight 50 m route along the X axis, lane-centred at y = 0.
planning_msgs::msg::Route straightRoute()
{
  planning_msgs::msg::Route route;
  route.header.frame_id = "map";
  route.total_length_m = 50.0;
  route.start_lanelet_id = "lanelet_test_1";
  route.goal_lanelet_id = "lanelet_test_1";

  for (int i = 0; i <= 50; ++i) {
    planning_msgs::msg::RouteWaypoint wp;
    wp.x = static_cast<double>(i);
    wp.y = 0.0;
    wp.z = 0.0;
    wp.heading = 0.0;
    wp.curvature = 0.0;
    wp.road_half_width = 4.0;
    wp.lane_half_width = 2.0;
    wp.is_junction = false;
    route.waypoints.push_back(wp);
  }
  return route;
}

nav_msgs::msg::Odometry odomAt(double x, double y)
{
  nav_msgs::msg::Odometry odom;
  odom.header.frame_id = "map";
  odom.pose.pose.position.x = x;
  odom.pose.pose.position.y = y;
  odom.pose.pose.orientation.w = 1.0;  // heading 0
  return odom;
}

}  // namespace

class LocalPlannerNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    node_ = std::make_shared<local_planner::LocalPlannerNode>();
    tester_ = std::make_shared<rclcpp::Node>("local_planner_node_test_driver");

    route_pub_ = tester_->create_publisher<planning_msgs::msg::Route>(
      "/mission_planner/route", rclcpp::QoS(1).transient_local().reliable());
    odom_pub_ = tester_->create_publisher<nav_msgs::msg::Odometry>(
      "/carla/ego_vehicle/odometry", rclcpp::QoS(10).reliable());
    trajectory_sub_ = tester_->create_subscription<planning_msgs::msg::Trajectory>(
      "/local_planner/trajectory", rclcpp::QoS(10).reliable(),
      [this](const planning_msgs::msg::Trajectory::ConstSharedPtr & msg) {
        latest_trajectory_ = *msg;
      });

    executor_.add_node(node_);
    executor_.add_node(tester_);
  }

  // Publishes the route and the odometry, then spins both nodes until a trajectory
  // referencing this odometry sample arrives, or the timeout elapses.
  bool driveUntilTrajectory(
    const planning_msgs::msg::Route & route, const nav_msgs::msg::Odometry & odom,
    std::chrono::milliseconds timeout = std::chrono::milliseconds(2000))
  {
    latest_trajectory_.reset();
    route_pub_->publish(route);
    odom_pub_->publish(odom);

    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      odom_pub_->publish(odom);
      executor_.spin_some(std::chrono::milliseconds(50));
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
      if (latest_trajectory_.has_value()) {
        return true;
      }
    }
    return false;
  }

  std::shared_ptr<local_planner::LocalPlannerNode> node_;
  std::shared_ptr<rclcpp::Node> tester_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Publisher<planning_msgs::msg::Route>::SharedPtr route_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Subscription<planning_msgs::msg::Trajectory>::SharedPtr trajectory_sub_;
  std::optional<planning_msgs::msg::Trajectory> latest_trajectory_;
};

// Regression test for the dead cross-track check: once the ego is farther from the route
// than path_trim.max_cross_track_error (3.0 m default) and not avoiding, the node must stop
// instead of silently building a trajectory from a nearest-waypoint window that has lost
// the route.
TEST_F(LocalPlannerNodeTest, StopsWhenFarOffRouteOutsideAvoidance)
{
  const auto route = straightRoute();
  const auto odom = odomAt(10.0, 5.0);  // 5 m lateral offset: past the 3.0 m limit

  ASSERT_TRUE(driveUntilTrajectory(route, odom)) << "No trajectory published within timeout";

  const auto & traj = *latest_trajectory_;
  ASSERT_EQ(traj.points.size(), 2u) << "Fallback stop trajectory should be exactly two points";
  EXPECT_DOUBLE_EQ(traj.points[0].max_velocity_mps, 0.0);
  EXPECT_FALSE(traj.points[0].is_stop_point);
  EXPECT_TRUE(traj.points[1].is_stop_point);
  EXPECT_EQ(traj.points[1].stop_reason, "cross_track_error_exceeded");
}

// Staying within the limit must not be affected: this is the case the fix must not break.
TEST_F(LocalPlannerNodeTest, FollowsRouteNormallyWhenWithinCrossTrackLimit)
{
  const auto route = straightRoute();
  const auto odom = odomAt(10.0, 0.2);  // 0.2 m lateral offset: well within the 3.0 m limit

  ASSERT_TRUE(driveUntilTrajectory(route, odom)) << "No trajectory published within timeout";

  const auto & traj = *latest_trajectory_;
  EXPECT_GT(traj.points.size(), 2u) << "Normal route following should not collapse to a stop pair";
  for (const auto & pt : traj.points) {
    EXPECT_NE(pt.stop_reason, "cross_track_error_exceeded");
  }
}

// Inside goal_reached_threshold the stop must stay at the goal, not jump to the ego pose:
// a stop at the ego (speed cap 0) made the car brake at full force about 1 m short of it.
TEST_F(LocalPlannerNodeTest, GoalReachedKeepsTheStopAtTheGoal)
{
  const auto route = straightRoute();     // goal at x = 50
  const auto odom = odomAt(49.0, 0.0);    // 1 m out, inside the 1.5 m threshold

  ASSERT_TRUE(driveUntilTrajectory(route, odom)) << "No trajectory published within timeout";

  const auto & traj = *latest_trajectory_;
  ASSERT_EQ(traj.points.size(), 2u);
  EXPECT_TRUE(traj.points.back().is_stop_point);
  EXPECT_EQ(traj.points.back().stop_reason, "goal");
  EXPECT_NEAR(traj.points.back().pose.position.x, 50.0, 1e-6);
  EXPECT_GT(traj.points.front().max_velocity_mps, 0.0) << "hold point must not cap speed at 0";
}
