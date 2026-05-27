// Copyright 2026 Abdelrahman Eldesouky
// SPDX-License-Identifier: MIT

#ifndef MISSION_PLANNER__ROUTE_ENRICHMENT_HPP_
#define MISSION_PLANNER__ROUTE_ENRICHMENT_HPP_

#include <string>
#include <utility>
#include <vector>

#include "hd_map/hd_map.hpp"
#include "mission_planner/mission_planner.hpp"

namespace mission_planner
{

/**
 * @brief One route waypoint enriched with metadata for downstream planning modules.
 */
struct EnrichedWaypoint
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double heading_rad{0.0};
  bool is_junction{false};
  double road_half_width{0.0};
  double lane_half_width{0.0};
  double curvature{0.0};
};

/**
 * @brief A Route with per-waypoint metadata filled in, ready to publish.
 */
struct EnrichedRoute
{
  std::vector<EnrichedWaypoint> waypoints;
  double total_length_m{0.0};
  std::string start_lanelet_id;
  std::string goal_lanelet_id;
};

/**
 * @brief Road and lane half-width at a point on a lanelet.
 *
 * `lane_half_width` is the distance to the nearer of the lanelet's own two
 * boundaries: correct for the lane the point is on.
 *
 * `road_half_width` is the sum of the distances to both of the lanelet's own
 * boundaries. Every road in the current map is one lane per direction (see
 * hd_map's RoadLanesHaveNoLaneChangeNeighbours test): a lanelet's own
 * boundaries are the road's real curb on one side and the shared virtual
 * median on the other, so the two directions' lanes are equal width and
 * together span the whole road -- the sum of the distances to this lane's
 * own two boundaries equals this lane's own width, which is half the total
 * road width. This under-counts a road built with more than one lane per
 * direction (none exist in the current map).
 *
 * Falls back to `default_half_width` / `default_half_width / 2` when the
 * lanelet or its boundaries are not found.
 *
 * @param map                Loaded HD map.
 * @param x                  Point X in map frame (metres).
 * @param y                  Point Y in map frame (metres).
 * @param lanelet_id         Lanelet the point belongs to.
 * @param default_half_width Fallback road half-width when boundaries are unavailable.
 * @return                   (road_half_width, lane_half_width) in metres.
 */
std::pair<double, double> computeLaneWidths(
  const hd_map::HDMap & map, double x, double y, const std::string & lanelet_id,
  double default_half_width);

/**
 * @brief Three-point curvature estimate: kappa = 4A / (a*b*c).
 *
 * Returns 0 if any pair of points is closer than `min_distance`, or if the
 * three points are nearly collinear (triangle area below `min_area`).
 */
double computeCurvature(
  const RoutePoint & prev, const RoutePoint & curr, const RoutePoint & next, double min_distance,
  double min_area);

/**
 * @brief Build an EnrichedRoute from a planned Route.
 *
 * Widths are computed per-waypoint from the HD map. Curvature is computed
 * across the whole flattened waypoint sequence rather than being reset at
 * each lanelet boundary, so lanelet entry/exit points (including junction
 * entries, where curvature matters most for velocity profiling) get a real
 * three-point estimate instead of copying the previous lanelet's last value.
 *
 * @param route                 Planned route.
 * @param map                   Loaded HD map (for lane/road widths).
 * @param default_half_width    Fallback road half-width (see computeLaneWidths).
 * @param min_curvature_distance Minimum point spacing for a curvature estimate.
 * @param min_curvature_area     Minimum triangle area for a curvature estimate.
 * @return                      Enriched route, ready to copy into a Route message.
 */
EnrichedRoute enrichRoute(
  const Route & route, const hd_map::HDMap & map, double default_half_width,
  double min_curvature_distance, double min_curvature_area);

}  // namespace mission_planner

#endif  // MISSION_PLANNER__ROUTE_ENRICHMENT_HPP_
