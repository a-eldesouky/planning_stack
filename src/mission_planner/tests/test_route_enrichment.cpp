// Copyright 2026 Abdelrahman Eldesouky
// SPDX-License-Identifier: MIT

// Tests for the pure route-enrichment functions (widths, curvature) used by
// MissionPlannerNode::routeToMsg(). Kept separate from test_mission_planner.cpp because
// these exercise node-side logic that used to live, untested, in mission_planner_node.cpp.

#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <string>

#include "mission_planner/mission_planner.hpp"
#include "mission_planner/route_enrichment.hpp"

#ifndef TOWN01_MAP_PATH
#define TOWN01_MAP_PATH "Town01_lanelet2.osm"
#endif

namespace
{
constexpr double kMinCurvatureDistance = 0.1;
constexpr double kMinCurvatureArea = 1e-6;
constexpr double kDefaultHalfWidth = 4.0;
}  // namespace

using mission_planner::RoutePoint;

class RouteEnrichmentTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    planner_ = std::make_unique<mission_planner::MissionPlanner>(TOWN01_MAP_PATH);
    ASSERT_TRUE(planner_->isReady());
  }

  std::unique_ptr<mission_planner::MissionPlanner> planner_;
};

// --- computeCurvature -------------------------------------------------------------

TEST(ComputeCurvatureTest, StraightLineIsZero)
{
  const RoutePoint a{0.0, 0.0, 0.0, 0.0};
  const RoutePoint b{1.0, 0.0, 0.0, 0.0};
  const RoutePoint c{2.0, 0.0, 0.0, 0.0};
  EXPECT_DOUBLE_EQ(
    mission_planner::computeCurvature(a, b, c, kMinCurvatureDistance, kMinCurvatureArea), 0.0);
}

TEST(ComputeCurvatureTest, RightAngleCornerIsPositive)
{
  const RoutePoint a{0.0, 0.0, 0.0, 0.0};
  const RoutePoint b{1.0, 0.0, 0.0, 0.0};
  const RoutePoint c{1.0, 1.0, 0.0, 0.0};
  const double kappa =
    mission_planner::computeCurvature(a, b, c, kMinCurvatureDistance, kMinCurvatureArea);
  EXPECT_NEAR(kappa, std::sqrt(2.0), 1e-9);
}

TEST(ComputeCurvatureTest, CoincidentPointsAreZero)
{
  const RoutePoint a{0.0, 0.0, 0.0, 0.0};
  const RoutePoint b{0.01, 0.0, 0.0, 0.0};  // closer than kMinCurvatureDistance
  const RoutePoint c{1.0, 1.0, 0.0, 0.0};
  EXPECT_DOUBLE_EQ(
    mission_planner::computeCurvature(a, b, c, kMinCurvatureDistance, kMinCurvatureArea), 0.0);
}

// --- computeLaneWidths -------------------------------------------------------------

TEST_F(RouteEnrichmentTest, UnknownLaneletUsesDefaults)
{
  const auto widths = mission_planner::computeLaneWidths(
    planner_->getMap(), 0.0, 0.0, "lanelet_999999999", kDefaultHalfWidth);
  EXPECT_DOUBLE_EQ(widths.first, kDefaultHalfWidth);
  EXPECT_DOUBLE_EQ(widths.second, kDefaultHalfWidth / 2.0);
}

TEST_F(RouteEnrichmentTest, RoadHalfWidthIsTwiceLaneHalfWidthOnACenteredPoint)
{
  // Every road in Town01 is one lane each way (hd_map's
  // RoadLanesHaveNoLaneChangeNeighbours test): a lanelet's own two boundaries span
  // exactly half the curb-to-curb road width, so for a point on its centerline,
  // road_half_width should come out close to 2x lane_half_width.
  const auto * lane = planner_->findNearestLanelet({154.0, -29.0, 0.0, -M_PI / 2});
  ASSERT_NE(lane, nullptr);
  const auto & c = lane->centerline[lane->centerline.size() / 2];

  const auto widths = mission_planner::computeLaneWidths(
    planner_->getMap(), c.position.x, c.position.y, lane->id, kDefaultHalfWidth);
  const double road_half_width = widths.first;
  const double lane_half_width = widths.second;

  EXPECT_GT(lane_half_width, 0.1);
  EXPECT_NEAR(road_half_width, 2.0 * lane_half_width, 0.3) << lane->id;
}

// --- enrichRoute: curvature must see across lanelet boundaries ---------------------

TEST_F(RouteEnrichmentTest, CurvatureIsContinuousAcrossLaneletBoundaries)
{
  // Same T-junction scenario as Town01PlannerTest.RouteThroughTJunction: three
  // lanelets, so there are two lanelet-boundary seams to check.
  const auto result =
    planner_->plan({154.0, -29.0, 0.0, -M_PI / 2}, {123.0, -55.5, 0.0, -M_PI});
  ASSERT_TRUE(result.has_value());
  ASSERT_EQ(result->lanelets.size(), 3u);

  const auto enriched = mission_planner::enrichRoute(
    *result, planner_->getMap(), kDefaultHalfWidth, kMinCurvatureDistance, kMinCurvatureArea);

  // Re-flatten independently (not via enrichRoute's internals) as the oracle.
  std::vector<RoutePoint> flat;
  for (const auto & rl : result->lanelets) {
    for (const auto & wp : rl.waypoints) {
      flat.push_back(wp);
    }
  }
  ASSERT_EQ(flat.size(), enriched.waypoints.size());
  ASSERT_GT(flat.size(), 4u);

  for (size_t i = 1; i + 1 < flat.size(); ++i) {
    const double expected = mission_planner::computeCurvature(
      flat[i - 1], flat[i], flat[i + 1], kMinCurvatureDistance, kMinCurvatureArea);
    EXPECT_NEAR(enriched.waypoints[i].curvature, expected, 1e-9) << "waypoint " << i;
  }
}

TEST_F(RouteEnrichmentTest, EnrichedRouteCarriesStartGoalAndLength)
{
  const auto result =
    planner_->plan({154.0, -29.0, 0.0, -M_PI / 2}, {123.0, -55.5, 0.0, -M_PI});
  ASSERT_TRUE(result.has_value());

  const auto enriched = mission_planner::enrichRoute(
    *result, planner_->getMap(), kDefaultHalfWidth, kMinCurvatureDistance, kMinCurvatureArea);

  EXPECT_EQ(enriched.start_lanelet_id, result->lanelets.front().id);
  EXPECT_EQ(enriched.goal_lanelet_id, result->lanelets.back().id);
  EXPECT_DOUBLE_EQ(enriched.total_length_m, result->total_length_m);
  for (const auto & wp : enriched.waypoints) {
    EXPECT_GT(wp.road_half_width, 0.0);
    EXPECT_GT(wp.lane_half_width, 0.0);
  }
}
