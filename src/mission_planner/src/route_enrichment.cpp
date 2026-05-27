// Copyright 2026 Abdelrahman Eldesouky
// SPDX-License-Identifier: MIT

#include "mission_planner/route_enrichment.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace mission_planner
{

std::pair<double, double> computeLaneWidths(
  const hd_map::HDMap & map, double x, double y, const std::string & lanelet_id,
  double default_half_width)
{
  const hd_map::Lanelet * lanelet = map.getLaneletById(lanelet_id);

  if (!lanelet || lanelet->left_boundary.empty() || lanelet->right_boundary.empty()) {
    return {default_half_width, default_half_width / 2.0};
  }

  double left_dist = std::numeric_limits<double>::infinity();
  double right_dist = std::numeric_limits<double>::infinity();

  for (const auto & bp : lanelet->left_boundary) {
    left_dist = std::min(left_dist, std::hypot(bp.x - x, bp.y - y));
  }
  for (const auto & bp : lanelet->right_boundary) {
    right_dist = std::min(right_dist, std::hypot(bp.x - x, bp.y - y));
  }

  const double lane_half_width = std::min(left_dist, right_dist);
  const double road_half_width = left_dist + right_dist;

  return {road_half_width, lane_half_width};
}

double computeCurvature(
  const RoutePoint & prev, const RoutePoint & curr, const RoutePoint & next, double min_distance,
  double min_area)
{
  const double ax = prev.x - curr.x;
  const double ay = prev.y - curr.y;
  const double bx = next.x - curr.x;
  const double by = next.y - curr.y;

  // Twice the signed triangle area.
  const double cross = ax * by - ay * bx;

  const double norm_a = std::hypot(ax, ay);
  const double norm_b = std::hypot(bx, by);
  const double norm_c = std::hypot(next.x - prev.x, next.y - prev.y);

  if (
    norm_a < min_distance || norm_b < min_distance || norm_c < min_distance)
  {
    return 0.0;
  }

  if (std::abs(cross) < min_area) {
    return 0.0;
  }

  return (2.0 * std::abs(cross)) / (norm_a * norm_b * norm_c);
}

EnrichedRoute enrichRoute(
  const Route & route, const hd_map::HDMap & map, double default_half_width,
  double min_curvature_distance, double min_curvature_area)
{
  EnrichedRoute enriched;

  if (!route.lanelets.empty()) {
    enriched.start_lanelet_id = route.lanelets.front().id;
    enriched.goal_lanelet_id = route.lanelets.back().id;
  }
  enriched.total_length_m = route.total_length_m;

  // Flatten across lanelet boundaries first: curvature needs real neighbours on both
  // sides, including at a lanelet's first/last waypoint, which a per-lanelet loop
  // cannot see past.
  struct FlatPoint
  {
    RoutePoint pt;
    bool is_junction;
    const std::string * lanelet_id;
  };

  std::vector<FlatPoint> flat;
  size_t total = 0;
  for (const auto & rl : route.lanelets) {
    total += rl.waypoints.size();
  }
  flat.reserve(total);

  for (const auto & rl : route.lanelets) {
    for (const auto & wp : rl.waypoints) {
      flat.push_back({wp, rl.is_junction, &rl.id});
    }
  }

  enriched.waypoints.reserve(flat.size());

  for (size_t i = 0; i < flat.size(); ++i) {
    const FlatPoint & f = flat[i];
    EnrichedWaypoint ewp;
    ewp.x = f.pt.x;
    ewp.y = f.pt.y;
    ewp.z = f.pt.z;
    ewp.heading_rad = f.pt.heading_rad;
    ewp.is_junction = f.is_junction;

    const auto widths = computeLaneWidths(map, f.pt.x, f.pt.y, *f.lanelet_id, default_half_width);
    ewp.road_half_width = widths.first;
    ewp.lane_half_width = widths.second;

    if (i > 0 && i + 1 < flat.size()) {
      ewp.curvature = computeCurvature(
        flat[i - 1].pt, f.pt, flat[i + 1].pt, min_curvature_distance, min_curvature_area);
    } else if (!enriched.waypoints.empty()) {
      ewp.curvature = enriched.waypoints.back().curvature;
    } else {
      ewp.curvature = 0.0;
    }

    enriched.waypoints.push_back(ewp);
  }

  return enriched;
}

}  // namespace mission_planner
