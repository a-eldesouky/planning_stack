// Copyright 2026 Abdelrahman Eldesouky
// SPDX-License-Identifier: MIT

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "behavior_planner/constraints.hpp"

namespace
{

namespace c = behavior_planner::constraints;
using planning_msgs::msg::BehaviorCommand;
using planning_msgs::msg::StopConstraint;

constexpr double kStandstillGap = 3.0;
constexpr double kLeaderHalfLength = 2.25;
constexpr double kEgoHalfLength = 1.15;

const c::FollowParams kFollow{};  // standstill 3 m, time gap 1.5 s, gain 0.3, RSS 0.5 s / 3 / 8

BehaviorCommand freshCommand(double nominal = 8.0)
{
  BehaviorCommand cmd;
  c::reset(cmd, nominal);
  return cmd;
}

}  // namespace

TEST(Constraints, ResetIsLaneFollowAtNominalSpeed)
{
  BehaviorCommand cmd;
  cmd.maneuver = BehaviorCommand::MANEUVER_AVOID_OBSTACLE;
  c::addStop(cmd, 5.0, StopConstraint::REASON_TRAFFIC_LIGHT);
  c::reset(cmd, 8.0);
  EXPECT_EQ(cmd.maneuver, BehaviorCommand::MANEUVER_LANE_FOLLOW);
  EXPECT_FLOAT_EQ(cmd.speed_limit, 8.0f);
  EXPECT_TRUE(cmd.stops.empty());
}

TEST(Constraints, SpeedLimitsCombineByMinimumInAnyOrder)
{
  auto a = freshCommand();
  c::limitSpeed(a, 3.0, c::kAvoidance);
  c::limitSpeed(a, 5.0, StopConstraint::REASON_LEAD_VEHICLE);

  auto b = freshCommand();
  c::limitSpeed(b, 5.0, StopConstraint::REASON_LEAD_VEHICLE);
  c::limitSpeed(b, 3.0, c::kAvoidance);

  EXPECT_FLOAT_EQ(a.speed_limit, 3.0f);
  EXPECT_FLOAT_EQ(b.speed_limit, 3.0f);
  EXPECT_EQ(a.reason, c::kAvoidance);
  EXPECT_EQ(b.reason, c::kAvoidance);

  auto looser = freshCommand(4.0);
  c::limitSpeed(looser, 6.0, StopConstraint::REASON_LEAD_VEHICLE);
  EXPECT_FLOAT_EQ(looser.speed_limit, 4.0f) << "a looser limit must not raise the speed";
}

TEST(Constraints, NearestStopBinds)
{
  auto cmd = freshCommand();
  c::addStop(cmd, 12.0, StopConstraint::REASON_TRAFFIC_LIGHT);
  c::addStop(cmd, 4.0, StopConstraint::REASON_LEAD_VEHICLE);
  c::finalizeReason(cmd);
  ASSERT_EQ(cmd.stops.size(), 2u);
  EXPECT_EQ(cmd.reason, StopConstraint::REASON_LEAD_VEHICLE);
}

TEST(Constraints, StopDistanceIsClampedAtZero)
{
  auto cmd = freshCommand();
  c::addStop(cmd, -2.0, StopConstraint::REASON_LEAD_VEHICLE);
  EXPECT_FLOAT_EQ(cmd.stops.front().distance, 0.0f);
}

TEST(Constraints, YellowDilemmaZone)
{
  // 8 m/s needs 10.7 m to stop at 3 m/s^2.
  EXPECT_TRUE(c::shouldStopForYellow(8.0, 15.0, 3.0));
  EXPECT_FALSE(c::shouldStopForYellow(8.0, 6.0, 3.0));
  EXPECT_TRUE(c::shouldStopForYellow(0.0, 0.5, 3.0));
}

TEST(Constraints, StaticLeaderGivesStopBehindItWithGap)
{
  const double center = 20.0;
  const auto r = c::leadVehicleConstraint(
    center, kLeaderHalfLength, kEgoHalfLength, 0.0, 6.0, kFollow);
  const double expected = center - kLeaderHalfLength - kEgoHalfLength - kStandstillGap;
  EXPECT_TRUE(r.stop);
  EXPECT_NEAR(r.stop_distance, expected, 1e-9);
  EXPECT_FALSE(r.limit_speed) << "a stopped leader is handled by the stop point alone";
}

// Regression (CARLA): a stop behind a moving leader made the profile cap the speed at what
// still allowed stopping there, so the gap settled at 13.4 m instead of 9 m at 4 m/s.
TEST(Constraints, MovingLeaderAtTheDesiredGapIsFollowedBySpeedNotAStop)
{
  // 4 m/s behind a 4 m/s leader: desired gap 3 + 1.5 * 4 = 9 m, RSS minimum 6.67 m.
  const double center = 9.0 + kLeaderHalfLength + kEgoHalfLength;
  const auto r = c::leadVehicleConstraint(
    center, kLeaderHalfLength, kEgoHalfLength, 4.0, 4.0, kFollow);
  EXPECT_FALSE(r.stop);
  EXPECT_TRUE(r.limit_speed);
  EXPECT_NEAR(r.speed_limit, 4.0, 1e-9);
}

TEST(Constraints, GapAboveDesiredLetsTheEgoClose)
{
  const double center = 13.0 + kLeaderHalfLength + kEgoHalfLength;  // 4 m above desired
  const auto r = c::leadVehicleConstraint(
    center, kLeaderHalfLength, kEgoHalfLength, 4.0, 4.0, kFollow);
  EXPECT_FALSE(r.stop);
  EXPECT_NEAR(r.speed_limit, 4.0 + 0.3 * 4.0, 1e-9);
}

TEST(Constraints, MovingLeaderTooCloseSlowsAndAddsTheSafetyStop)
{
  // Ego at 8 m/s wants 3 + 1.5 * 8 = 15 m of bumper gap; here it has 10 m, below the RSS
  // minimum 3 + 8 * 0.5 + 64 / 6 - 16 / 16 = 16.67 m.
  const double center = 10.0 + kLeaderHalfLength + kEgoHalfLength;
  const auto r = c::leadVehicleConstraint(
    center, kLeaderHalfLength, kEgoHalfLength, 4.0, 8.0, kFollow);
  EXPECT_TRUE(r.limit_speed);
  EXPECT_NEAR(r.speed_limit, 4.0 + 0.3 * (10.0 - 15.0), 1e-9);
  EXPECT_TRUE(r.stop);
  EXPECT_NEAR(r.stop_distance, 10.0 - kStandstillGap, 1e-9);
}

TEST(Constraints, MovingLeaderFarAheadDoesNotCapSpeed)
{
  const double center = 40.0;
  const auto r = c::leadVehicleConstraint(
    center, kLeaderHalfLength, kEgoHalfLength, 4.0, 8.0, kFollow);
  EXPECT_FALSE(r.stop);
  EXPECT_GT(r.speed_limit, 8.0) << "the limit must not bind above the 8 m/s cruise speed";
}

TEST(Constraints, SafeFollowingGapIsRss)
{
  EXPECT_NEAR(c::safeFollowingGap(0.0, 0.0, kFollow), kStandstillGap, 1e-9);
  EXPECT_NEAR(c::safeFollowingGap(4.0, 4.0, kFollow), 3.0 + 2.0 + 16.0 / 6.0 - 1.0, 1e-9);
  // Leader faster than the ego can need: never below the standstill gap.
  EXPECT_NEAR(c::safeFollowingGap(1.0, 10.0, kFollow), kStandstillGap, 1e-9);
}

// The case the old priority tree got wrong: a car stopped between the ego and a red light.
// Both stops are kept and the nearer one (the car) binds.
TEST(Constraints, CarQueuedBeforeRedLightStopsBehindTheCar)
{
  auto cmd = freshCommand();
  const double light_distance = 11.0;
  c::addStop(cmd, light_distance, StopConstraint::REASON_TRAFFIC_LIGHT);

  const double car_center = 9.0;
  const auto lead = c::leadVehicleConstraint(
    car_center, kLeaderHalfLength, kEgoHalfLength, 0.0, 5.0, kFollow);
  c::addStop(cmd, lead.stop_distance, StopConstraint::REASON_LEAD_VEHICLE);
  c::finalizeReason(cmd);

  EXPECT_EQ(cmd.reason, StopConstraint::REASON_LEAD_VEHICLE);
  double nearest = 1e9;
  for (const auto & s : cmd.stops) {
    nearest = std::min(nearest, static_cast<double>(s.distance));
  }
  EXPECT_LT(nearest, light_distance);
}
