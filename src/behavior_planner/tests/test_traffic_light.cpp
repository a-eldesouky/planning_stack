// Copyright 2026 Abdelrahman Eldesouky
// SPDX-License-Identifier: MIT

#include <gtest/gtest.h>

#include <cmath>

#include "behavior_planner/behavior_context.hpp"
#include "behavior_planner/route_geometry.hpp"

namespace
{

using behavior_planner::BehaviorContext;
using behavior_planner::TrafficLightEntry;
using behavior_planner::TrafficLightState;

constexpr auto kRed = static_cast<uint8_t>(TrafficLightState::Red);
constexpr auto kGreen = static_cast<uint8_t>(TrafficLightState::Green);

// Straight route along +x from 0 to 100 m, ego at `ego_x` heading +x.
void setUp(BehaviorContext & ctx, double ego_x)
{
  for (int i = 0; i <= 100; ++i) {
    planning_msgs::msg::RouteWaypoint wp;
    wp.x = i;
    wp.y = 0.0;
    ctx.global_route.waypoints.push_back(wp);
  }
  ctx.ego_odom.pose.pose.position.x = ego_x;
  ctx.ego_odom.pose.pose.orientation.w = 1.0;
  ctx.params.ego_length = 2.2;
  ctx.params.traffic_light_detection_distance = 45.0;
}

TrafficLightEntry light(uint32_t id, uint8_t state, double x, double y)
{
  TrafficLightEntry tl;
  tl.id = id;
  tl.state = state;
  tl.stop_line_x = x;
  tl.stop_line_y = y;
  return tl;
}

}  // namespace

TEST(RouteGeometry, ProjectsOntoSegments)
{
  BehaviorContext ctx;
  setUp(ctx, 0.0);
  const auto p = behavior_planner::projectOntoRoute(ctx.global_route.waypoints, 12.5, 1.2);
  ASSERT_TRUE(p.has_value());
  EXPECT_NEAR(p->arc_length, 12.5, 1e-9);
  EXPECT_NEAR(p->lateral, 1.2, 1e-9);
}

TEST(RouteGeometry, StopLineFromTriggerVolume)
{
  // Town01 light 31 exactly as the bridge reports it. CARLA's own stop waypoint for this
  // light is (92.40, -217.19); the pole is 7 m past it.
  geometry_msgs::msg::Pose pose;
  pose.position.x = 94.9899673461914;
  pose.position.y = -209.9199981689453;
  pose.orientation.z = -8.655270368021028e-07;
  pose.orientation.w = 1.0;
  geometry_msgs::msg::Vector3 center;
  center.x = -2.4999775886535645;
  center.y = -7.270668029785156;
  const auto line = behavior_planner::trafficLightStopLine(pose, center);
  EXPECT_NEAR(line.x, 92.49, 0.01);
  EXPECT_NEAR(line.y, -217.19, 0.01);
}

TEST(RouteGeometry, StopLineRotatesWithTheLight)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = 10.0;
  pose.position.y = 5.0;
  pose.orientation.z = std::sin(M_PI / 4.0);  // yaw +90 deg
  pose.orientation.w = std::cos(M_PI / 4.0);
  geometry_msgs::msg::Vector3 center;
  center.x = 2.0;
  const auto line = behavior_planner::trafficLightStopLine(pose, center);
  EXPECT_NEAR(line.x, 10.0, 1e-9);
  EXPECT_NEAR(line.y, 7.0, 1e-9);
}

TEST(TrafficLight, PicksTheLineOnTheRouteAndMeasuresAlongIt)
{
  BehaviorContext ctx;
  setUp(ctx, 10.0);
  ctx.traffic_lights = {
    light(1, kRed, 40.0, 0.1),     // our lane, 30 m ahead
    light(2, kGreen, 38.0, 3.5),   // opposite lane, same junction
  };
  ctx.updateRelevantTrafficLight();
  EXPECT_EQ(ctx.relevant_traffic_light_state, kRed);
  EXPECT_NEAR(ctx.distance_to_traffic_light, 30.0, 1e-6);
}

TEST(TrafficLight, OtherApproachRedDoesNotStopUs)
{
  // A red light for the cross street is close to the route but not on it.
  BehaviorContext ctx;
  setUp(ctx, 10.0);
  ctx.traffic_lights = {light(1, kGreen, 25.0, 0.0), light(2, kRed, 27.0, 4.0)};
  ctx.updateRelevantTrafficLight();
  EXPECT_EQ(ctx.relevant_traffic_light_state, kGreen);
}

TEST(TrafficLight, StaysSelectedWhileWaitingAtTheLine)
{
  // Front bumper 1 m short of the line (ego center 1 + 1.1 m behind it). The old pole
  // heading cone lost the light here, released the stop and ran the red.
  BehaviorContext ctx;
  setUp(ctx, 50.0 - 2.1);
  ctx.traffic_lights = {light(1, kRed, 50.0, 0.0)};
  ctx.updateRelevantTrafficLight();
  EXPECT_EQ(ctx.relevant_traffic_light_state, kRed);
  EXPECT_NEAR(ctx.distance_to_traffic_light, 2.1, 1e-6);
}

TEST(TrafficLight, PassedLineIsIgnored)
{
  BehaviorContext ctx;
  setUp(ctx, 52.0);  // front bumper 3.1 m past the line
  ctx.traffic_lights = {light(1, kRed, 50.0, 0.0)};
  ctx.updateRelevantTrafficLight();
  EXPECT_EQ(ctx.relevant_traffic_light_state, static_cast<uint8_t>(TrafficLightState::Unknown));
}

TEST(TrafficLight, BeyondDetectionRangeIsIgnored)
{
  BehaviorContext ctx;
  setUp(ctx, 0.0);
  ctx.traffic_lights = {light(1, kRed, 60.0, 0.0)};
  ctx.updateRelevantTrafficLight();
  EXPECT_EQ(ctx.relevant_traffic_light_state, static_cast<uint8_t>(TrafficLightState::Unknown));
}
