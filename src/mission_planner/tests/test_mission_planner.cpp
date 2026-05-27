// Copyright 2026 Abdelrahman Eldesouky
// SPDX-License-Identifier: MIT

// Mission planner on Town01's Lanelet2 map, built by map_builder from the town's point
// cloud (share/hd_map/maps/Town01_lanelet2.osm). Lanelet ids come from the build, so the
// scenarios are set by position and heading. Frame: ROS map frame (heading in [-pi, pi]).
//
// The main scenario drives road 25 southbound at (154, -29), turns through a T junction
// and ends on road 9 westbound at (123, -55.5): 53.85 m on CARLA's own lanes.

#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <iostream>
#include <limits>
#include <memory>
#include <queue>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "mission_planner/mission_planner.hpp"

#ifndef TOWN01_MAP_PATH
#define TOWN01_MAP_PATH "Town01_lanelet2.osm"
#endif

using mission_planner::RoutePoint;

namespace
{
double angleDiff(double a, double b) {return std::abs(std::remainder(a - b, 2.0 * M_PI));}
}  // namespace

class Town01PlannerTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    planner_ = std::make_unique<mission_planner::MissionPlanner>(TOWN01_MAP_PATH);
    ASSERT_TRUE(planner_->isReady()) << "Failed to load: " << TOWN01_MAP_PATH;
  }

  std::unique_ptr<mission_planner::MissionPlanner> planner_;
};

TEST_F(Town01PlannerTest, MapLoads)
{
  EXPECT_GT(planner_->getMap().getAllLanelets().size(), 100u);
  EXPECT_EQ(planner_->getMap().getAllJunctions().size(), 12u);
}

TEST_F(Town01PlannerTest, InvalidMapPathThrows)
{
  EXPECT_THROW(mission_planner::MissionPlanner("/nonexistent/lanelet2_map.osm"),
               std::runtime_error);
}

TEST_F(Town01PlannerTest, SnapFollowsHeading)
{
  const auto * south = planner_->findNearestLanelet({154.0, -29.0, 0.0, -M_PI / 2});
  const auto * north = planner_->findNearestLanelet({158.0, -29.0, 0.0, M_PI / 2});
  ASSERT_NE(south, nullptr);
  ASSERT_NE(north, nullptr);
  EXPECT_NE(south->id, north->id);
  const auto & s = south->centerline[south->centerline.size() / 2];
  const auto & n = north->centerline[north->centerline.size() / 2];
  EXPECT_LT(angleDiff(s.heading_rad, -M_PI / 2), 0.2);
  EXPECT_LT(angleDiff(n.heading_rad, M_PI / 2), 0.2);
}

// A pose a few metres off the lane (on the curb, say) still snaps to the lane that runs
// its way, through the wider second search.
TEST_F(Town01PlannerTest, SnapReachesALaneUpToFiveMetresAway)
{
  const auto * on_lane = planner_->findNearestLanelet({154.0, -29.0, 0.0, -M_PI / 2});
  const auto * off_lane = planner_->findNearestLanelet({150.5, -29.0, 0.0, -M_PI / 2});
  ASSERT_NE(on_lane, nullptr);
  ASSERT_NE(off_lane, nullptr);
  EXPECT_EQ(off_lane->id, on_lane->id);
}

// Regression: with no matching lanelet nearby the planner used to snap by position alone,
// which in CARLA gave a 1.5 km loop for a 60 m trip and a re-plan loop after the car left
// the road. Such a pose must be rejected, so planning fails instead.
TEST_F(Town01PlannerTest, PoseFarFromAnyLaneIsRejected)
{
  EXPECT_EQ(planner_->findNearestLanelet({1000.0, 1000.0, 0.0, 0.0}), nullptr);
  EXPECT_FALSE(
    planner_->plan({154.0, -29.0, 0.0, -M_PI / 2}, {1000.0, 1000.0, 0.0, 0.0}).has_value());
  EXPECT_FALSE(
    planner_->plan({1000.0, 1000.0, 0.0, 0.0}, {123.0, -55.5, 0.0, -M_PI}).has_value());
}

TEST_F(Town01PlannerTest, RouteThroughTJunction)
{
  const auto result = planner_->plan({154.0, -29.0, 0.0, -M_PI / 2}, {123.0, -55.5, 0.0, -M_PI});
  ASSERT_TRUE(result.has_value());
  ASSERT_EQ(result->lanelets.size(), 3u);
  EXPECT_FALSE(result->lanelets[0].is_junction);
  EXPECT_TRUE(result->lanelets[1].is_junction);
  EXPECT_FALSE(result->lanelets[2].is_junction);
  EXPECT_NEAR(result->total_length_m, 53.85, 3.0);
  // start and end where asked, lanelets joined end to start
  const auto & first = result->lanelets.front().waypoints.front();
  const auto & last = result->lanelets.back().waypoints.back();
  EXPECT_LT(std::hypot(first.x - 154.0, first.y + 29.0), 3.0);
  EXPECT_LT(std::hypot(last.x - 123.0, last.y + 55.5), 3.0);
  for (size_t i = 1; i < result->lanelets.size(); ++i) {
    const auto & a = result->lanelets[i - 1].waypoints.back();
    const auto & b = result->lanelets[i].waypoints.front();
    EXPECT_LT(std::hypot(b.x - a.x, b.y - a.y), 1.5) << "gap after lanelet " << i - 1;
  }
}

TEST_F(Town01PlannerTest, WaypointsPresentWithValidHeadings)
{
  const auto result = planner_->plan({154.0, -29.0, 0.0, -M_PI / 2}, {123.0, -55.5, 0.0, -M_PI});
  ASSERT_TRUE(result.has_value());
  for (const auto & rl : result->lanelets) {
    EXPECT_FALSE(rl.waypoints.empty()) << rl.id;
    for (const auto & wp : rl.waypoints) {
      EXPECT_GE(wp.heading_rad, -M_PI - 0.01) << rl.id;
      EXPECT_LE(wp.heading_rad, M_PI + 0.01) << rl.id;
    }
  }
}

TEST_F(Town01PlannerTest, StartAndGoalOnSameLanelet)
{
  const auto result = planner_->plan({154.0, -15.0, 0.0, -M_PI / 2},
      {154.0, -40.0, 0.0, -M_PI / 2});
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->lanelets.size(), 1u);
}

TEST_F(Town01PlannerTest, LongRoadPlanSucceeds)
{
  const auto result = planner_->plan({396.4, -200.0, 0.0, M_PI / 2}, {396.4, -50.0, 0.0, M_PI / 2});
  ASSERT_TRUE(result.has_value());
  EXPECT_GT(result->total_length_m, 100.0);
}

TEST_F(Town01PlannerTest, MultiHopRouteSucceeds)
{
  const auto result = planner_->plan({154.0, -29.0, 0.0, -M_PI / 2}, {318.0, -55.5, 0.0, -M_PI});
  ASSERT_TRUE(result.has_value());
  EXPECT_GE(result->lanelets.size(), 3u);
  EXPECT_GT(result->total_length_m, 50.0);
}

TEST_F(Town01PlannerTest, EveryLaneReachesEveryOther)
{
  // Town01's junctions allow every movement but U-turns, so every lane can reach every other
  std::vector<const hd_map::Lanelet *> roads;
  for (const auto & lane : planner_->getMap().getAllLanelets()) {
    if (!lane.is_junction) {
      roads.push_back(&lane);
    }
  }
  ASSERT_GT(roads.size(), 30u);
  for (const auto * from : roads) {
    for (const auto * to : roads) {
      if (from == to) {
        continue;
      }
      const auto & a = from->centerline[from->centerline.size() / 2];
      const auto & b = to->centerline[to->centerline.size() / 2];
      const auto result = planner_->plan(
        {a.position.x, a.position.y, 0.0, a.heading_rad},
        {b.position.x, b.position.y, 0.0, b.heading_rad});
      ASSERT_TRUE(result.has_value()) << from->id << " -> " << to->id;
      EXPECT_EQ(result->lanelets.front().id, from->id);
      EXPECT_EQ(result->lanelets.back().id, to->id);
    }
  }
}

// Driven distance from one lanelet into its successor: connection gap + entered length.
// Re-implemented here on purpose so the oracle below does not share code with the planner.
static double oracleEdgeCost(const hd_map::Lanelet & from, const hd_map::Lanelet & to)
{
  const auto & a = from.centerline.back().position;
  const auto & b = to.centerline.front().position;
  return std::hypot(b.x - a.x, b.y - a.y) + to.length_m;
}

// Plain Dijkstra over the lanelet graph: the reference optimum A* must match.
static double dijkstraCost(
  const hd_map::HDMap & map, const std::string & from,
  const std::string & to)
{
  using Item = std::pair<double, std::string>;
  std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;
  std::unordered_map<std::string, double> dist;
  dist[from] = 0.0;
  open.push({0.0, from});
  while (!open.empty()) {
    const auto [d, id] = open.top();
    open.pop();
    if (id == to) {
      return d;
    }
    if (d > dist[id]) {
      continue;
    }
    const hd_map::Lanelet * cur = map.getLaneletById(id);
    for (const hd_map::Lanelet * succ : map.getSuccessors(id)) {
      const double nd = d + oracleEdgeCost(*cur, *succ);
      const auto it = dist.find(succ->id);
      if (it == dist.end() || nd < it->second) {
        dist[succ->id] = nd;
        open.push({nd, succ->id});
      }
    }
  }
  return std::numeric_limits<double>::infinity();
}

// A* returns optimal lanelet sequences (same cost as Dijkstra) across the map
TEST_F(Town01PlannerTest, AStarMatchesDijkstraOptimum)
{
  const auto & map = planner_->getMap();
  std::vector<const hd_map::Lanelet *> roads;
  for (const auto & lane : map.getAllLanelets()) {
    if (!lane.is_junction && lane.centerline.size() >= 3) {
      roads.push_back(&lane);
    }
  }

  int compared = 0;
  for (std::size_t i = 0; i < roads.size(); i += 5) {
    for (std::size_t j = 2; j < roads.size(); j += 5) {
      if (i == j) {
        continue;
      }
      const auto & a = roads[i]->centerline[roads[i]->centerline.size() / 2];
      const auto & b = roads[j]->centerline[roads[j]->centerline.size() / 2];
      const auto route = planner_->plan(
        mission_planner::RoutePoint{a.position.x, a.position.y, 0.0, a.heading_rad},
        mission_planner::RoutePoint{b.position.x, b.position.y, 0.0, b.heading_rad});
      if (!route || route->lanelets.size() < 2) {
        continue;
      }

      double astar_cost = 0.0;
      for (std::size_t k = 1; k < route->lanelets.size(); ++k) {
        astar_cost += oracleEdgeCost(
          *map.getLaneletById(route->lanelets[k - 1].id),
          *map.getLaneletById(route->lanelets[k].id));
      }
      const double best =
        dijkstraCost(map, route->lanelets.front().id, route->lanelets.back().id);
      EXPECT_NEAR(astar_cost, best, 1e-3)
        << route->lanelets.front().id << " -> " << route->lanelets.back().id;
      ++compared;
    }
  }
  std::cout << "[A* vs Dijkstra] compared " << compared << " start/goal pairs\n";
  EXPECT_GT(compared, 50);
}
