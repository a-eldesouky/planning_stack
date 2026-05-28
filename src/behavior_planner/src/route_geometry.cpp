// Copyright 2026 Abdelrahman Eldesouky
// SPDX-License-Identifier: MIT

#include "behavior_planner/route_geometry.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace behavior_planner
{

std::optional<RouteProjection> projectOntoRoute(
  const std::vector<planning_msgs::msg::RouteWaypoint> & route, double x, double y)
{
  if (route.size() < 2) {
    return std::nullopt;
  }

  RouteProjection best;
  best.lateral = std::numeric_limits<double>::max();
  double travelled = 0.0;
  for (std::size_t i = 1; i < route.size(); ++i) {
    const double ax = route[i - 1].x;
    const double ay = route[i - 1].y;
    const double dx = route[i].x - ax;
    const double dy = route[i].y - ay;
    const double length = std::hypot(dx, dy);
    if (length < 1e-9) {
      continue;
    }
    const double t = std::clamp(((x - ax) * dx + (y - ay) * dy) / (length * length), 0.0, 1.0);
    const double lateral = std::hypot(x - (ax + t * dx), y - (ay + t * dy));
    if (lateral < best.lateral) {
      best.lateral = lateral;
      best.arc_length = travelled + t * length;
    }
    travelled += length;
  }
  return best;
}

Point2 trafficLightStopLine(
  const geometry_msgs::msg::Pose & light_pose, const geometry_msgs::msg::Vector3 & trigger_center)
{
  const auto & q = light_pose.orientation;
  const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  return {
    light_pose.position.x + c * trigger_center.x - s * trigger_center.y,
    light_pose.position.y + s * trigger_center.x + c * trigger_center.y};
}

}  // namespace behavior_planner
