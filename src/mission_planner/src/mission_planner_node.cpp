// Copyright 2026 Abdelrahman Eldesouky
// SPDX-License-Identifier: MIT

#include "mission_planner/mission_planner_node.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "mission_planner/route_enrichment.hpp"
#include "planning_msgs/msg/route.hpp"

namespace mission_planner
{

MissionPlannerNode::MissionPlannerNode(const rclcpp::NodeOptions & options)
: Node("mission_planner_node", options), last_odom_(nullptr)
{
  declare_parameter<std::string>("hd_map_path", "");
  const std::string hd_map_path = get_parameter("hd_map_path").as_string();

  if (hd_map_path.empty()) {
    throw std::runtime_error("[MissionPlannerNode] Parameter 'hd_map_path' is not set");
  }

  try {
    planner_ = std::make_unique<MissionPlanner>(hd_map_path);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(
      get_logger(), "Failed to initialize MissionPlanner with map '%s': %s", hd_map_path.c_str(),
      e.what());
    throw;
  }

  // Parameterised topic names: consistent with Tasks 3-6 style.
  const auto odometry_topic =
    declare_parameter<std::string>("odometry_topic", "/carla/ego_vehicle/odometry");
  const auto goal_topic = declare_parameter<std::string>("goal_topic", "/goal_pose");
  const auto route_topic = declare_parameter<std::string>("route_topic", "/mission_planner/route");
  const auto route_display_topic =
    declare_parameter<std::string>("route_display_topic", "/mission_planner/route_display");

  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    odometry_topic, rclcpp::QoS(10),
    [this](const nav_msgs::msg::Odometry::ConstSharedPtr & msg) {onOdometry(msg);});

  goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
    goal_topic, rclcpp::QoS(10),
    [this](const geometry_msgs::msg::PoseStamped::ConstSharedPtr & msg) {onGoalPose(msg);});

  route_pub_ =
    create_publisher<planning_msgs::msg::Route>(route_topic, rclcpp::QoS(10).transient_local());

  route_display_pub_ =
    create_publisher<nav_msgs::msg::Path>(route_display_topic, rclcpp::QoS(10).transient_local());

  // Allow an immediate re-plan the first time a deviation is ever detected.
  last_replan_time_ = get_clock()->now() -
    rclcpp::Duration::from_seconds(kMinReplanIntervalS + 1.0);

  RCLCPP_INFO(get_logger(), "MissionPlannerNode ready: waiting for goal pose");
}

void MissionPlannerNode::onOdometry(const nav_msgs::msg::Odometry::ConstSharedPtr & msg)
{
  last_odom_ = msg;
  checkRouteDeviation(msg);
}

void MissionPlannerNode::checkRouteDeviation(const nav_msgs::msg::Odometry::ConstSharedPtr & msg)
{
  // Nothing planned yet, or this is the very first odometry before any goal.
  if (!current_route_ || !last_goal_) {
    return;
  }

  const double x = msg->pose.pose.position.x;
  const double y = msg->pose.pose.position.y;

  double min_dist = std::numeric_limits<double>::max();
  bool nearest_is_junction = false;
  for (const auto & rl : current_route_->lanelets) {
    for (const auto & wp : rl.waypoints) {
      const double dist = std::hypot(wp.x - x, wp.y - y);
      if (dist < min_dist) {
        min_dist = dist;
        nearest_is_junction = rl.is_junction;
      }
    }
  }

  if (min_dist <= kReplanDeviationThresholdM) {
    return;
  }

  // Ego's nearest route point sits inside a junction lanelet: swapping to a new route
  // here could pull it onto a different turn mid-way through. Hold off until it clears
  // the junction; the next odometry tick re-checks without consuming the re-plan throttle.
  if (nearest_is_junction) {
    RCLCPP_WARN(
      get_logger(),
      "Ego is %.1f m from the planned route but inside a junction lanelet: holding off re-plan",
      min_dist);
    return;
  }

  // Throttle: a failed re-plan should not be retried on every odometry tick.
  const rclcpp::Time now = get_clock()->now();
  if ((now - last_replan_time_).seconds() < kMinReplanIntervalS) {
    return;
  }
  last_replan_time_ = now;

  RCLCPP_WARN(
    get_logger(), "Ego is %.1f m from the planned route: re-planning to the same goal", min_dist);
  planAndPublish(last_goal_->x, last_goal_->y, last_goal_->heading_rad);
}

void MissionPlannerNode::onGoalPose(const geometry_msgs::msg::PoseStamped::ConstSharedPtr & msg)
{
  if (!last_odom_) {
    RCLCPP_WARN(get_logger(), "No odometry received yet: ignoring goal pose");
    return;
  }

  const double goal_x = msg->pose.position.x;
  const double goal_y = msg->pose.position.y;
  const double goal_yaw = quaternionToYaw(msg->pose.orientation);

  RCLCPP_INFO(
    get_logger(), "Goal received: (%.2f, %.2f) heading: %.2f rad", goal_x, goal_y, goal_yaw);

  planAndPublish(goal_x, goal_y, goal_yaw);
}

void MissionPlannerNode::planAndPublish(double goal_x, double goal_y, double goal_heading_rad)
{
  // Extract start pose from latest odometry.
  const double start_x = last_odom_->pose.pose.position.x;
  const double start_y = last_odom_->pose.pose.position.y;
  const double start_yaw = quaternionToYaw(last_odom_->pose.pose.orientation);

  RCLCPP_INFO(
    get_logger(), "Planning: start (%.2f, %.2f, %.2f rad) → goal (%.2f, %.2f, %.2f rad)", start_x,
    start_y, start_yaw, goal_x, goal_y, goal_heading_rad);

  // Plan the route using planner algorithm (A* search on lanelet graph)
  RoutePoint start{start_x, start_y, 0.0, start_yaw};
  RoutePoint goal{goal_x, goal_y, 0.0, goal_heading_rad};
  const auto result = planner_->plan(start, goal);

  if (!result) {
    RCLCPP_WARN(get_logger(), "Planning failed: no route published");
    return;
  }

  // Remember the active route and its goal so checkRouteDeviation() can re-plan if the
  // ego vehicle drifts off it.
  current_route_ = result;
  last_goal_ = RoutePoint{goal_x, goal_y, 0.0, goal_heading_rad};

  // Convert the route to an enriched route (includes road width, junction flags, curvature)
  // Path Planning must have x,y coordinates, heading, curvature, speed limit, and road/lane width
  // metadata for each waypoint.
  const planning_msgs::msg::Route route_msg = routeToMsg(*result);

  // Publish planning_msgs/Route
  route_pub_->publish(route_msg);

  // Publish nav_msgs/Path for RViz2 visualization (same waypoints, no metadata)
  route_display_pub_->publish(routeToDisplayPath(route_msg));

  RCLCPP_INFO(
    get_logger(), "Route published: %zu waypoints, %.1f m", route_msg.waypoints.size(),
    result->total_length_m);
}

planning_msgs::msg::Route MissionPlannerNode::routeToMsg(const Route & route)
{
  // Width/curvature enrichment lives in route_enrichment.{hpp,cpp} (pure library code,
  // unit-tested in tests/test_route_enrichment.cpp without needing a ROS runtime).
  const EnrichedRoute enriched = enrichRoute(
    route, planner_->getMap(), kDefaultRoadHalfWidth, kMinCurvatureDistance, kMinCurvatureArea);

  planning_msgs::msg::Route msg;
  msg.header.stamp = get_clock()->now();
  msg.header.frame_id = "map";
  msg.total_length_m = enriched.total_length_m;
  msg.start_lanelet_id = enriched.start_lanelet_id;
  msg.goal_lanelet_id = enriched.goal_lanelet_id;

  msg.waypoints.reserve(enriched.waypoints.size());
  for (const auto & ewp : enriched.waypoints) {
    planning_msgs::msg::RouteWaypoint rwp;
    rwp.x = ewp.x;
    rwp.y = ewp.y;
    rwp.z = ewp.z;
    rwp.heading = ewp.heading_rad;
    rwp.is_junction = ewp.is_junction;
    rwp.road_half_width = ewp.road_half_width;
    rwp.lane_half_width = ewp.lane_half_width;
    rwp.curvature = ewp.curvature;
    msg.waypoints.push_back(rwp);
  }

  return msg;
}

nav_msgs::msg::Path MissionPlannerNode::routeToDisplayPath(const planning_msgs::msg::Route & route)
{
  nav_msgs::msg::Path path;
  path.header = route.header;
  path.poses.reserve(route.waypoints.size());

  for (const auto & wp : route.waypoints) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header = route.header;
    ps.pose.position.x = wp.x;
    ps.pose.position.y = wp.y;
    ps.pose.position.z = wp.z;
    ps.pose.orientation.z = std::sin(wp.heading * 0.5);
    ps.pose.orientation.w = std::cos(wp.heading * 0.5);
    path.poses.push_back(ps);
  }

  return path;
}

double MissionPlannerNode::quaternionToYaw(const geometry_msgs::msg::Quaternion & q)
{
  // Standard yaw extraction from quaternion
  // yaw = atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

}  // namespace mission_planner

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  try {
    auto node = std::make_shared<mission_planner::MissionPlannerNode>();
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("mission_planner_node"), "Fatal error: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
