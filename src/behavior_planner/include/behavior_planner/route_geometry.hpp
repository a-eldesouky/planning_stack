// Copyright 2026 Abdelrahman Eldesouky
// SPDX-License-Identifier: MIT

#ifndef BEHAVIOR_PLANNER__ROUTE_GEOMETRY_HPP_
#define BEHAVIOR_PLANNER__ROUTE_GEOMETRY_HPP_

#include <optional>
#include <vector>

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "planning_msgs/msg/route_waypoint.hpp"

namespace behavior_planner
{

/// A point expressed in route coordinates.
struct RouteProjection
{
  double arc_length{0.0};  ///< Distance along the route from its first waypoint [m]
  double lateral{0.0};     ///< Unsigned distance from the route polyline [m]
};

/**
 * @brief Project a point onto the route polyline (closest segment wins).
 * @return std::nullopt when the route has fewer than two waypoints.
 */
std::optional<RouteProjection> projectOntoRoute(
  const std::vector<planning_msgs::msg::RouteWaypoint> & route, double x, double y);

/// A 2D point in the map frame.
struct Point2
{
  double x{0.0};
  double y{0.0};
};

/**
 * @brief Stop line of a CARLA traffic light in the map frame.
 *
 * CARLA places each light's trigger volume on the lane it controls, centered on the
 * stop line; the pole itself usually stands several metres past the line. The bridge
 * reports the trigger center in the light's own frame, so it is rotated by the light's
 * yaw and added to the pole position.
 */
Point2 trafficLightStopLine(
  const geometry_msgs::msg::Pose & light_pose, const geometry_msgs::msg::Vector3 & trigger_center);

}  // namespace behavior_planner

#endif  // BEHAVIOR_PLANNER__ROUTE_GEOMETRY_HPP_
