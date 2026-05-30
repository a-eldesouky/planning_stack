// Copyright 2026 Abdelrahman Eldesouky
// SPDX-License-Identifier: MIT

#include "local_planner/trajectory_constraints.hpp"

#include <algorithm>
#include <cmath>

namespace local_planner
{

namespace
{

void markStop(TrajectoryPoint & pt, const std::string & reason)
{
  pt.max_velocity_mps = 0.0;
  pt.is_stop_point = true;
  pt.stop_reason = reason;
}

double segmentLength(const TrajectoryPoint & a, const TrajectoryPoint & b)
{
  return std::hypot(b.pose.x - a.pose.x, b.pose.y - a.pose.y);
}

}  // namespace

double pathLength(const std::vector<TrajectoryPoint> & path)
{
  double length = 0.0;
  for (std::size_t i = 1; i < path.size(); ++i) {
    length += segmentLength(path[i - 1], path[i]);
  }
  return length;
}

bool clipAtDistance(
  std::vector<TrajectoryPoint> & path, double distance, const std::string & reason)
{
  if (path.empty()) {
    return false;
  }
  if (distance <= 0.0) {
    path.resize(1);
    markStop(path.front(), reason);
    return true;
  }

  double travelled = 0.0;
  for (std::size_t i = 1; i < path.size(); ++i) {
    const double seg = segmentLength(path[i - 1], path[i]);
    if (travelled + seg >= distance) {
      const double t = seg > 1e-9 ? (distance - travelled) / seg : 0.0;
      TrajectoryPoint stop = path[i];
      stop.pose.x = path[i - 1].pose.x + t * (path[i].pose.x - path[i - 1].pose.x);
      stop.pose.y = path[i - 1].pose.y + t * (path[i].pose.y - path[i - 1].pose.y);
      stop.pose.z = path[i - 1].pose.z + t * (path[i].pose.z - path[i - 1].pose.z);
      path.resize(i);
      markStop(stop, reason);
      path.push_back(stop);
      return true;
    }
    travelled += seg;
  }
  return false;
}

void applyCreepZone(std::vector<TrajectoryPoint> & path, double creep_distance, double creep_speed)
{
  if (path.size() < 2 || creep_distance <= 0.0) {
    return;
  }
  const auto cap = static_cast<decltype(path.front().max_velocity_mps)>(std::max(creep_speed, 0.0));
  double from_end = 0.0;
  for (std::size_t i = path.size() - 1; i-- > 0; ) {
    from_end += segmentLength(path[i], path[i + 1]);
    if (from_end > creep_distance) {
      break;
    }
    path[i].max_velocity_mps = std::min(path[i].max_velocity_mps, cap);
  }
}

std::vector<Obstacle> deflateObstacles(
  const std::vector<Obstacle> & obstacles, double inflation, double margin)
{
  std::vector<Obstacle> out;
  out.reserve(obstacles.size());
  for (const auto & obs : obstacles) {
    out.push_back({obs.x, obs.y, std::max(obs.radius - inflation, 0.0) + std::max(margin, 0.0)});
  }
  return out;
}

bool clipBeforeCollision(
  std::vector<TrajectoryPoint> & path, const HybridAStar & checker,
  const std::vector<Obstacle> & obstacles, const std::string & reason)
{
  if (path.empty() || obstacles.empty()) {
    return false;
  }
  for (std::size_t i = 0; i < path.size(); ++i) {
    if (checker.isCollisionFree(path[i].pose, obstacles)) {
      continue;
    }
    // Stop at the last point that is still free (or where we are, if even that is blocked).
    const std::size_t keep = std::max<std::size_t>(i, 1);
    path.resize(keep);
    markStop(path.back(), reason);
    return true;
  }
  return false;
}

}  // namespace local_planner
