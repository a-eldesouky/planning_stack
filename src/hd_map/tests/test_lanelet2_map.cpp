// Copyright 2026 Abdelrahman Eldesouky
// SPDX-License-Identifier: MIT

// HDMap loaded from the Lanelet2 map that map_builder builds from Town01's point cloud.
// Town01 has 12 T junctions with one lane each way on every road: 6 movements each.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <set>
#include <string>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include "hd_map/hd_map.hpp"

using hd_map::HDMap;
using hd_map::Lanelet;

class Lanelet2MapTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    const std::string path =
      ament_index_cpp::get_package_share_directory("hd_map") + "/maps/Town01_lanelet2.osm";
    map_ = std::make_unique<HDMap>();
    ASSERT_TRUE(map_->load(path)) << "Failed to load " << path;
  }

  static void TearDownTestSuite() {map_.reset();}

  static std::unique_ptr<HDMap> map_;
};

std::unique_ptr<HDMap> Lanelet2MapTest::map_ = nullptr;

TEST_F(Lanelet2MapTest, Loaded)
{
  EXPECT_TRUE(map_->isLoaded());
  EXPECT_EQ(map_->getMetadata().format, "lanelet2_osm");
  EXPECT_EQ(map_->getMetadata().total_lanelets,
            static_cast<int>(map_->getAllLanelets().size()));
}

TEST_F(Lanelet2MapTest, TwelveTJunctionsWithSixMovementsEach)
{
  ASSERT_EQ(map_->getAllJunctions().size(), 12u);
  for (const auto & j : map_->getAllJunctions()) {
    EXPECT_EQ(j.internal_lane_ids.size(), 6u) << "junction " << j.id;
    EXPECT_EQ(j.approach_lane_ids.size(), 3u) << "junction " << j.id;
    for (const auto & id : j.internal_lane_ids) {
      EXPECT_TRUE(map_->isInJunction(id));
      EXPECT_EQ(map_->getLaneletById(id)->junction_id, j.id);
    }
  }
}

TEST_F(Lanelet2MapTest, NetworkHasNoDeadEnds)
{
  // Town01 is a closed network: every lane can be entered and left
  for (const auto & lane : map_->getAllLanelets()) {
    EXPECT_FALSE(map_->getSuccessors(lane.id).empty()) << lane.id;
    EXPECT_FALSE(map_->getPredecessors(lane.id).empty()) << lane.id;
  }
}

TEST_F(Lanelet2MapTest, ConnectivityIsSymmetric)
{
  for (const auto & lane : map_->getAllLanelets()) {
    for (const Lanelet * next : map_->getSuccessors(lane.id)) {
      const auto & preds = next->predecessors;
      EXPECT_NE(std::find(preds.begin(), preds.end(), lane.id), preds.end())
        << lane.id << " -> " << next->id;
    }
  }
}

TEST_F(Lanelet2MapTest, SuccessorsStartWhereLanesEnd)
{
  for (const auto & lane : map_->getAllLanelets()) {
    const auto & end = lane.centerline.back().position;
    for (const Lanelet * next : map_->getSuccessors(lane.id)) {
      const auto & start = next->centerline.front().position;
      EXPECT_LT(std::hypot(start.x - end.x, start.y - end.y), 0.1) << lane.id << " -> " << next->id;
    }
  }
}

TEST_F(Lanelet2MapTest, GeometryIsConsistent)
{
  for (const auto & lane : map_->getAllLanelets()) {
    ASSERT_GE(lane.centerline.size(), 2u) << lane.id;
    EXPECT_GT(lane.length_m, 0.0);
    EXPECT_FALSE(lane.left_boundary.empty());
    EXPECT_FALSE(lane.right_boundary.empty());
    // the left boundary lies to the left of the direction of travel
    const auto & c = lane.centerline[lane.centerline.size() / 2];
    const auto & l = lane.left_boundary[lane.left_boundary.size() / 2];
    const double cross = std::cos(c.heading_rad) * (l.y - c.position.y) -
      std::sin(c.heading_rad) * (l.x - c.position.x);
    EXPECT_GT(cross, 0.0) << lane.id;
    // Town01 is flat
    EXPECT_LT(std::abs(c.position.z), 0.1);
  }
}

TEST_F(Lanelet2MapTest, RoadLanesHaveNoLaneChangeNeighbours)
{
  // every Town01 road is one lane each way: the lane beside a lane runs the other way
  for (const auto & lane : map_->getAllLanelets()) {
    EXPECT_TRUE(lane.left_neighbor.empty()) << lane.id;
    EXPECT_TRUE(lane.right_neighbor.empty()) << lane.id;
  }
}

TEST_F(Lanelet2MapTest, MapNameFromFile)
{
  EXPECT_NE(map_->getMetadata().map_name.find("Town01"), std::string::npos);
}

TEST_F(Lanelet2MapTest, UnknownIdsGiveNothing)
{
  EXPECT_EQ(map_->getLaneletById("lanelet_999999999"), nullptr);
  EXPECT_TRUE(map_->getSuccessors("lanelet_999999999").empty());
  EXPECT_TRUE(map_->getPredecessors("lanelet_999999999").empty());
  EXPECT_FALSE(map_->isInJunction("lanelet_999999999"));
  EXPECT_EQ(map_->getJunctionById(-1), nullptr);
  EXPECT_EQ(map_->getJunctionById(9999), nullptr);
}

TEST_F(Lanelet2MapTest, LookupsAgree)
{
  for (const auto & lane : map_->getAllLanelets()) {
    const Lanelet * found = map_->getLaneletById(lane.id);
    ASSERT_NE(found, nullptr);
    EXPECT_EQ(found, &lane);
    EXPECT_EQ(map_->isInJunction(lane.id), lane.is_junction);
    if (!lane.is_junction) {
      EXPECT_EQ(lane.junction_id, -1);
    }
  }
  for (const auto & j : map_->getAllJunctions()) {
    EXPECT_EQ(map_->getJunctionById(j.id), &j);
  }
}

TEST_F(Lanelet2MapTest, NearestLaneletAtEgoSpawn)
{
  // the validation ego spawn area (ROS frame, heading north): a road lane runs through it
  const Lanelet * nearest = map_->getNearestLanelet(339.0, -314.0);
  ASSERT_NE(nearest, nullptr);
  EXPECT_FALSE(nearest->is_junction);
  double best = 1e9;
  for (const auto & p : nearest->centerline) {
    best = std::min(best, std::hypot(p.position.x - 339.0, p.position.y + 314.0));
  }
  EXPECT_LT(best, 3.0);
}

TEST_F(Lanelet2MapTest, MissingFileFails)
{
  HDMap map;
  EXPECT_FALSE(map.load("/nonexistent/lanelet2_map.osm"));
  EXPECT_FALSE(map.isLoaded());
}
