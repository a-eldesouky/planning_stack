// Copyright 2026 Abdelrahman Eldesouky
// SPDX-License-Identifier: MIT

#ifndef LOCAL_PLANNER__TRAJECTORY_CONSTRAINTS_HPP_
#define LOCAL_PLANNER__TRAJECTORY_CONSTRAINTS_HPP_

#include <string>
#include <vector>

#include "local_planner/hybrid_astar.hpp"
#include "local_planner/planning_types.hpp"

namespace local_planner
{

/// Arc length of a path [m].
double pathLength(const std::vector<TrajectoryPoint> & path);

/**
 * @brief End the path exactly `distance` metres along it and mark that point as a stop.
 *
 * Points beyond the stop are dropped; the stop point is interpolated between the two
 * surrounding points. A distance at or below zero keeps only a stop at the first point.
 * A distance beyond the end leaves the path unchanged.
 *
 * @return True when the path was shortened.
 */
bool clipAtDistance(
  std::vector<TrajectoryPoint> & path, double distance, const std::string & reason);

/// Cap speed at `creep_speed` over the last `creep_distance` metres before the final point.
void applyCreepZone(std::vector<TrajectoryPoint> & path, double creep_distance, double creep_speed);

/**
 * @brief Shrink inflated obstacle circles back towards their real size, plus a margin.
 *
 * The circles from ObstacleProcessor carry a planning inflation that is right for
 * choosing an avoidance path but too wide for a last-resort collision check: it would
 * stop the vehicle next to cars parked at the curb.
 */
std::vector<Obstacle> deflateObstacles(
  const std::vector<Obstacle> & obstacles, double inflation, double margin);

/**
 * @brief Safety net: stop before the first path point whose footprint hits an obstacle.
 *
 * Runs on the final trajectory in every mode, independent of the behavior planner's
 * decision, so a wrong decision upstream cannot drive the vehicle into something.
 *
 * @return True when the path was shortened.
 */
bool clipBeforeCollision(
  std::vector<TrajectoryPoint> & path, const HybridAStar & checker,
  const std::vector<Obstacle> & obstacles, const std::string & reason);

}  // namespace local_planner

#endif  // LOCAL_PLANNER__TRAJECTORY_CONSTRAINTS_HPP_
