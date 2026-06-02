// Copyright 2026 Abdelrahman Eldesouky
// SPDX-License-Identifier: MIT

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

#include "controller/longitudinal_map.hpp"
#include "controller/pure_pursuit_controller.hpp"
#include "controller/vehicle_model.hpp"

namespace
{

using controller::ControlInput;
using controller::PurePursuitController;
using controller::PurePursuitControllerParams;
using controller::TrajectoryPoint;
using controller::VehicleModel;
using controller::VehicleModelParams;
using controller::VehicleState;

constexpr double kPi = 3.14159265358979323846;

// Matches config/controller_params.yaml (front steering only, as actuated in CARLA).
VehicleModelParams frontSteerModel()
{
  VehicleModelParams p;
  p.wheelbase = 1.545;
  p.lf = 0.7725;
  p.lr = 0.7725;
  p.max_front_steer = 0.2792;
  p.max_rear_steer = 0.2792;
  p.max_steering_rate = 0.17;
  p.max_accel = 3.0;
  p.max_decel = 4.0;
  p.enable_rear_steering = false;
  return p;
}

PurePursuitControllerParams yamlControllerParams()
{
  PurePursuitControllerParams p;
  p.lookahead_distance = 4.0;
  p.min_lookahead_distance = 3.0;
  p.lookahead_time_gain = 0.3;
  p.kp_speed = 0.8;
  p.ki_speed = 0.05;
  p.kd_speed = 0.02;
  p.integral_limit = 35.0;
  return p;
}

std::vector<TrajectoryPoint> straightLine(double y, double length, double spacing, double v)
{
  std::vector<TrajectoryPoint> pts;
  for (double x = 0.0; x <= length; x += spacing) {
    pts.push_back(TrajectoryPoint{x, y, 0.0, v, false, {}});
  }
  return pts;
}

// Counter-clockwise circle centered at (0, radius), starting at the origin heading +x.
std::vector<TrajectoryPoint> circle(double radius, double turns, double spacing, double v)
{
  std::vector<TrajectoryPoint> pts;
  const double total = turns * 2.0 * kPi * radius;
  for (double s = 0.0; s <= total; s += spacing) {
    const double th = s / radius;
    pts.push_back(
      TrajectoryPoint{radius * std::sin(th), radius * (1.0 - std::cos(th)), th, v, false, {}});
  }
  return pts;
}

// Points from the one nearest the ego onwards, like the ROS node feeds the controller.
// The search only moves forward from the previous nearest index (as the node's sliding
// window does), so a path that revisits the same place is followed in order.
std::vector<TrajectoryPoint> windowAhead(
  const std::vector<TrajectoryPoint> & path, const VehicleState & s, std::size_t count,
  std::size_t & nearest)
{
  constexpr std::size_t kSearchAhead = 40;
  const std::size_t search_end = std::min(path.size(), nearest + kSearchAhead);
  double best = std::numeric_limits<double>::max();
  for (std::size_t i = nearest; i < search_end; ++i) {
    const double d = std::hypot(path[i].x - s.x, path[i].y - s.y);
    if (d < best) {
      best = d;
      nearest = i;
    }
  }
  const std::size_t end = std::min(path.size(), nearest + count);
  return {path.begin() + static_cast<std::ptrdiff_t>(nearest),
    path.begin() + static_cast<std::ptrdiff_t>(end)};
}

struct SimResult
{
  double max_abs_error{0.0};
  double rms_error{0.0};
  VehicleState final_state;
};

// Closed loop with the kinematic model, including the steering-rate limit the node applies.
template<typename ErrorFn>
SimResult simulate(
  const std::vector<TrajectoryPoint> & path, VehicleState state, double duration,
  double settle_time, ErrorFn lateral_error, int steer_delay_steps = 0)
{
  const VehicleModelParams mp = frontSteerModel();
  const VehicleModel model{mp};
  PurePursuitController pp{yamlControllerParams(), mp};

  constexpr double kDt = 0.05;
  double steer = 0.0;
  double sum_sq = 0.0;
  int samples = 0;
  std::size_t nearest = 0;
  std::vector<double> steer_queue;
  SimResult r;

  for (double t = 0.0; t < duration; t += kDt) {
    const auto window = windowAhead(path, state, 80, nearest);
    const auto out = pp.computeCommand(state, window, kDt);
    EXPECT_TRUE(out.valid) << "invalid command at t=" << t << " s, window=" << window.size()
                           << " points, pose=(" << state.x << ", " << state.y << ")";
    steer = model.applySteeringRateLimit(out.delta_front, steer, kDt);
    // Optional actuation delay: CARLA applies commands a few control ticks late.
    steer_queue.push_back(steer);
    const double applied = steer_queue.size() > static_cast<std::size_t>(steer_delay_steps) ?
      steer_queue[steer_queue.size() - 1 - static_cast<std::size_t>(steer_delay_steps)] : 0.0;
    state = model.propagate(state, model.coordinateSteering(applied, out.acceleration), kDt);

    if (t >= settle_time) {
      const double e = lateral_error(state);
      r.max_abs_error = std::max(r.max_abs_error, std::abs(e));
      sum_sq += e * e;
      ++samples;
    }
  }
  r.rms_error = samples > 0 ? std::sqrt(sum_sq / samples) : 0.0;
  r.final_state = state;
  return r;
}

}  // namespace

TEST(PurePursuit, RejectsShortTrajectoryOrBadTimestep)
{
  PurePursuitController pp{yamlControllerParams(), frontSteerModel()};
  const VehicleState s{};
  EXPECT_FALSE(pp.computeCommand(s, {}, 0.05).valid);
  EXPECT_FALSE(pp.computeCommand(s, straightLine(0.0, 0.5, 1.0, 5.0), 0.05).valid);
  EXPECT_FALSE(pp.computeCommand(s, straightLine(0.0, 20.0, 1.0, 5.0), 0.0).valid);
}

TEST(PurePursuit, StraightAheadGivesZeroSteer)
{
  PurePursuitController pp{yamlControllerParams(), frontSteerModel()};
  const auto out = pp.computeCommand(VehicleState{0.0, 0.0, 0.0, 5.0},
      straightLine(0.0, 30.0, 0.5, 5.0), 0.05);
  ASSERT_TRUE(out.valid);
  EXPECT_NEAR(out.delta_front, 0.0, 1e-9);
  EXPECT_NEAR(out.cross_track_error, 0.0, 1e-9);
}

TEST(PurePursuit, SteersTowardThePath)
{
  PurePursuitController pp{yamlControllerParams(), frontSteerModel()};
  // ROS convention: +y is left, positive steer turns left.
  const auto left = pp.computeCommand(VehicleState{0.0, 0.0, 0.0, 5.0},
      straightLine(1.0, 30.0, 0.5, 5.0), 0.05);
  const auto right = pp.computeCommand(VehicleState{0.0, 0.0, 0.0, 5.0},
      straightLine(-1.0, 30.0, 0.5, 5.0), 0.05);
  EXPECT_GT(left.delta_front, 0.0);
  EXPECT_LT(right.delta_front, 0.0);
  EXPECT_NEAR(left.delta_front, -right.delta_front, 1e-9);
}

TEST(PurePursuit, CircleGivesAckermannSteerAngle)
{
  const auto mp = frontSteerModel();
  PurePursuitController pp{yamlControllerParams(), mp};
  constexpr double kRadius = 20.0;
  // Any lookahead point on the circle yields curvature 1/R for a vehicle on the circle.
  const auto out = pp.computeCommand(VehicleState{0.0, 0.0, 0.0, 5.0},
      circle(kRadius, 0.5, 0.25, 5.0), 0.05);
  ASSERT_TRUE(out.valid);
  EXPECT_NEAR(out.delta_front, std::atan(mp.wheelbase / kRadius), 1e-3);
}

TEST(PurePursuit, SteeringSaturatesAtLimit)
{
  const auto mp = frontSteerModel();
  PurePursuitController pp{yamlControllerParams(), mp};
  const auto out = pp.computeCommand(VehicleState{0.0, 0.0, 0.0, 1.0},
      circle(1.0, 0.5, 0.05, 1.0), 0.05);
  EXPECT_NEAR(std::abs(out.delta_front), mp.max_front_steer, 1e-9);
}

TEST(PurePursuit, StopPointAtFrontCommandsBraking)
{
  PurePursuitController pp{yamlControllerParams(), frontSteerModel()};
  auto traj = straightLine(0.0, 20.0, 0.5, 5.0);
  traj.front().is_stop_point = true;
  traj.front().v = 0.0;
  const auto out = pp.computeCommand(VehicleState{0.0, 0.0, 0.0, 4.0}, traj, 0.05);
  EXPECT_DOUBLE_EQ(out.target_speed, 0.0);
  EXPECT_LT(out.acceleration, 0.0);
}

// Approaching a stop: the profile still allows 3 m/s at 1 m but is 0 at the 4 m
// steering lookahead. The speed target must follow the near preview, otherwise the car
// slows to a crawl metres before the line (seen in CARLA: 12 s at 0.2 m/s).
TEST(PurePursuit, SpeedTargetUsesNearPreviewNotSteeringLookahead)
{
  auto params = yamlControllerParams();
  params.speed_preview_time = 0.5;
  PurePursuitController pp{params, frontSteerModel()};
  auto traj = straightLine(0.0, 20.0, 0.5, 0.0);
  for (auto & pt : traj) {
    pt.v = std::max(0.0, 3.0 * (4.0 - pt.x) / 3.0);  // 4 m/s at x=0, 3 at x=1, 0 from x=4
  }
  const auto out = pp.computeCommand(VehicleState{0.0, 0.0, 0.0, 2.0}, traj, 0.05);
  EXPECT_NEAR(out.target_speed, 3.0, 1e-6) << "preview = 2 m/s * 0.5 s = 1 m";
}

// From standstill the profile is 0 m/s at the car and ramps up ahead of it.
TEST(PurePursuit, PullsAwayFromStandstill)
{
  PurePursuitController pp{yamlControllerParams(), frontSteerModel()};
  auto traj = straightLine(0.0, 20.0, 0.25, 0.0);
  for (auto & pt : traj) {
    pt.v = std::sqrt(2.0 * 2.0 * pt.x);  // forward pass from v0 = 0 at a_max = 2 m/s^2
  }
  const auto out = pp.computeCommand(VehicleState{0.0, 0.0, 0.0, 0.0}, traj, 0.05);
  EXPECT_GT(out.target_speed, 1.0);
  // Feedforward carries the planned 2 m/s^2; the PID alone would ask for well under 1.
  EXPECT_GT(out.acceleration, 1.8);
}

TEST(PurePursuit, AccelerationIsClampedToVehicleLimits)
{
  const auto mp = frontSteerModel();
  PurePursuitController pp{yamlControllerParams(), mp};
  const auto speed_up = pp.computeCommand(VehicleState{0.0, 0.0, 0.0, 0.0},
      straightLine(0.0, 30.0, 0.5, 30.0), 0.05);
  EXPECT_LE(speed_up.acceleration, mp.max_accel);
  pp.reset();
  const auto slow_down = pp.computeCommand(VehicleState{0.0, 0.0, 0.0, 30.0},
      straightLine(0.0, 30.0, 0.5, 0.0), 0.05);
  EXPECT_GE(slow_down.acceleration, -mp.max_decel);
}

TEST(VehicleModelTest, RejectsInvalidParams)
{
  auto p = frontSteerModel();
  p.wheelbase = 0.0;
  EXPECT_THROW(VehicleModel{p}, std::invalid_argument);
  p = frontSteerModel();
  p.max_decel = -1.0;
  EXPECT_THROW(VehicleModel{p}, std::invalid_argument);
}

TEST(VehicleModelTest, NormalizeAngleWrapsAndHandlesNonFinite)
{
  // 3*pi wraps to the boundary; either sign of pi is a correct representative.
  EXPECT_NEAR(std::abs(VehicleModel::normalizeAngle(3.0 * kPi)), kPi, 1e-9);
  EXPECT_NEAR(VehicleModel::normalizeAngle(-2.5 * kPi), -0.5 * kPi, 1e-9);
  EXPECT_NEAR(VehicleModel::normalizeAngle(1e9), std::remainder(1e9, 2.0 * kPi), 1e-6);
  EXPECT_DOUBLE_EQ(VehicleModel::normalizeAngle(std::numeric_limits<double>::infinity()), 0.0);
  EXPECT_DOUBLE_EQ(VehicleModel::normalizeAngle(std::nan("")), 0.0);
}

TEST(VehicleModelTest, SteeringRateLimitBoundsChange)
{
  const auto mp = frontSteerModel();
  const VehicleModel model{mp};
  const double next = model.applySteeringRateLimit(mp.max_front_steer, 0.0, 0.1);
  EXPECT_NEAR(next, mp.max_steering_rate * 0.1, 1e-12);
}

TEST(VehicleModelTest, CarlaCommandIsNormalized)
{
  const auto mp = frontSteerModel();
  const VehicleModel model{mp};
  const auto cmd = model.toCarlaControl(ControlInput{mp.max_front_steer * 2.0, 0.0, -100.0});
  EXPECT_DOUBLE_EQ(cmd.steer, 1.0);
  EXPECT_DOUBLE_EQ(cmd.throttle, 0.0);
  EXPECT_DOUBLE_EQ(cmd.brake, 1.0);
}

// Regression (CARLA): full brake at ~1 m/s, 0.5 m before every stop, was a 4 m/s^2 step
// and a 20 m/s^3 jerk spike. The stop-zone brake must match the deceleration needed.
TEST(VehicleModelTest, StoppingBrakeMatchesRequiredDeceleration)
{
  const auto mp = frontSteerModel();
  const VehicleModel model{mp};

  // 1.5 m/s, 0.5 m out: needs 2.25 m/s^2; drag gives coast_decel, the brake the rest.
  EXPECT_NEAR(model.stoppingBrake(1.5, 0.5), (2.25 - mp.coast_decel) / mp.max_decel, 1e-9);
  // Slow roll with room to spare: drag alone stops it, brake off.
  EXPECT_DOUBLE_EQ(model.stoppingBrake(0.5, 0.5), 0.0);
  // The same roll close to the line needs more than drag: the brake comes in.
  EXPECT_GE(model.stoppingBrake(0.5, 0.1), VehicleModel::kMinStopBrake);
  // Fast and at the line: saturates.
  EXPECT_DOUBLE_EQ(model.stoppingBrake(3.0, 0.1), 1.0);
  // At or past the point the distance is floored, so the brake is hard, not infinite.
  EXPECT_DOUBLE_EQ(model.stoppingBrake(1.0, 0.0), 1.0);
  // Standstill: hold full brake.
  EXPECT_DOUBLE_EQ(model.stoppingBrake(0.05, 0.3), 1.0);
}

TEST(ClosedLoop, ConvergesToStraightLineFromLateralOffset)
{
  const auto path = straightLine(0.0, 400.0, 0.5, 5.0);
  const auto r = simulate(path, VehicleState{0.0, 1.5, 0.0, 5.0}, 30.0, 15.0,
      [](const VehicleState & s) {return s.y;});
  std::cout << "[closed-loop straight] max |e| = " << r.max_abs_error
            << " m, rms = " << r.rms_error << " m\n";
  EXPECT_LT(r.max_abs_error, 0.10);
}

TEST(ClosedLoop, TracksCircleAtCruiseSpeed)
{
  constexpr double kRadius = 20.0;
  const auto path = circle(kRadius, 2.0, 0.5, 5.0);
  const auto r = simulate(path, VehicleState{0.0, 0.0, 0.0, 5.0}, 30.0, 10.0,
      [](const VehicleState & s) {return std::hypot(s.x, s.y - kRadius) - kRadius;});
  std::cout << "[closed-loop circle R=20 m] max |e| = " << r.max_abs_error
            << " m, rms = " << r.rms_error << " m\n";
  EXPECT_LT(r.max_abs_error, 0.50);
  EXPECT_NEAR(r.final_state.v, 5.0, 0.5);
}

// 40 m straight, 90 degree left turn of the given radius, then 40 m straight. Every point
// carries the speed the profiler would allow in the turn, sqrt(a_lat_max * R).
std::vector<TrajectoryPoint> rightAngleTurn(double radius, double v)
{
  std::vector<TrajectoryPoint> pts;
  for (double s = 0.0; s < 40.0; s += 0.5) {
    pts.push_back(TrajectoryPoint{s, 0.0, 0.0, v, false, {}});
  }
  for (double s = 0.0; s < 0.5 * kPi * radius; s += 0.5) {
    const double th = s / radius;
    pts.push_back(
      TrajectoryPoint{40.0 + radius * std::sin(th), radius * (1.0 - std::cos(th)), th, v, false,
        {}});
  }
  for (double s = 0.0; s <= 40.0; s += 0.5) {
    pts.push_back(TrajectoryPoint{40.0 + radius, radius + s, 0.5 * kPi, v, false, {}});
  }
  return pts;
}

// Distance from the vehicle to the turn's path (straight, arc, straight).
double turnPathError(const VehicleState & s, double radius)
{
  if (s.x <= 40.0) {
    return s.y;
  }
  if (s.y >= radius) {
    return s.x - (40.0 + radius);
  }
  return radius - std::hypot(s.x - 40.0, s.y - radius);
}

// Tight Town01-style junction turn at its curvature speed limit, with 100 ms of steering
// delay. Guards against the lookahead being too long (corner cutting) or too short (unstable).
TEST(ClosedLoop, TightTurnStaysCloseAndStable)
{
  constexpr double kALatMax = 2.5;
  for (const double radius : {6.0, 8.0}) {
    const double v = std::sqrt(kALatMax * radius);
    // Stop 10 m before the end of the path so the window always has points ahead.
    const double duration = (80.0 + 0.5 * kPi * radius - 10.0) / v;
    const auto r = simulate(rightAngleTurn(radius, v), VehicleState{0.0, 0.0, 0.0, v}, duration,
      0.0,
        [radius](const VehicleState & s) {return turnPathError(s, radius);}, 2);
    std::cout << "[closed-loop 90 deg turn R=" << radius << " m, v=" << v
              << " m/s, 100 ms delay] max |e| = " << r.max_abs_error << " m\n";
    EXPECT_LT(r.max_abs_error, 0.8) << "R=" << radius;
  }
}

// ---------------------------------------------------------------------------
// LongitudinalMap
// ---------------------------------------------------------------------------

namespace
{

// Shaped like a measured car: coasting decelerates more at higher speed, throttle and
// brake responses are monotonic but not linear.
controller::LongitudinalMap testMap()
{
  return controller::LongitudinalMap(
    {0.0, 5.0, 10.0},
    {0.0, 0.5, 1.0},
    {{0.0, -1.0, -2.0}, {2.0, 1.0, 0.0}, {3.0, 2.5, 2.0}},
    {0.0, 0.2, 1.0},
    {{0.0, -1.0, -2.0}, {-2.0, -3.0, -4.0}, {-8.0, -8.0, -8.0}});
}

}  // namespace

TEST(LongitudinalMap, InvertsThrottleAndBrake)
{
  const auto map = testMap();
  // 5 m/s: throttle 0.5 gives +1.0, brake 0.2 gives -3.0.
  auto cmd = map.command(1.0, 5.0);
  EXPECT_NEAR(cmd.throttle, 0.5, 1e-9);
  EXPECT_DOUBLE_EQ(cmd.brake, 0.0);
  cmd = map.command(-3.0, 5.0);
  EXPECT_DOUBLE_EQ(cmd.throttle, 0.0);
  EXPECT_NEAR(cmd.brake, 0.2, 1e-9);
  // Between table speeds it interpolates: at 7.5 m/s throttle 0.5 gives +0.5.
  EXPECT_NEAR(map.command(0.5, 7.5).throttle, 0.5, 1e-9);
}

// A mild deceleration request that coasting already exceeds must become a light
// throttle, not a brake (CARLA's engine braking is strong).
TEST(LongitudinalMap, MildDecelerationIsLessThrottleNotBrake)
{
  const auto map = testMap();
  EXPECT_DOUBLE_EQ(map.coastAcceleration(10.0), -2.0);
  const auto cmd = map.command(-1.0, 10.0);
  EXPECT_GT(cmd.throttle, 0.0);
  EXPECT_DOUBLE_EQ(cmd.brake, 0.0);
}

TEST(LongitudinalMap, SaturatesAndHandlesNonFinite)
{
  const auto map = testMap();
  EXPECT_DOUBLE_EQ(map.command(10.0, 5.0).throttle, 1.0);
  EXPECT_DOUBLE_EQ(map.command(-20.0, 5.0).brake, 1.0);
  EXPECT_DOUBLE_EQ(map.command(std::nan(""), 5.0).brake, 1.0);
}

// Measurement noise can make a column non-monotonic; the inverse must still be.
TEST(LongitudinalMap, NoisyTableIsMadeMonotonic)
{
  const controller::LongitudinalMap map(
    {0.0, 10.0}, {0.0, 0.5, 1.0}, {{0.0, 0.0}, {2.0, 2.0}, {1.5, 1.5}},
    {0.0, 1.0}, {{0.0, 0.0}, {-8.0, -8.0}});
  double prev = -1.0;
  for (double a = 0.0; a <= 2.0; a += 0.1) {
    const double th = map.command(a, 5.0).throttle;
    EXPECT_GE(th, prev);
    prev = th;
  }
}

TEST(LongitudinalMap, LoadsCsvAndRejectsBadFiles)
{
  const std::string dir = ::testing::TempDir();
  const std::string accel = dir + "/accel_map.csv";
  const std::string brake = dir + "/brake_map.csv";
  std::ofstream(accel) << "default,0,10\n0,0.0,-1.0\n1,3.0,2.0\n";
  std::ofstream(brake) << "default,0,10\n0,0.0,-1.0\n1,-8.0,-8.0\n";
  const controller::LongitudinalMap map(accel, brake);
  EXPECT_NEAR(map.command(1.0, 0.0).throttle, 1.0 / 3.0, 1e-9);

  EXPECT_THROW(controller::LongitudinalMap(dir + "/missing.csv", brake), std::runtime_error);
  const std::string other = dir + "/brake_other.csv";
  std::ofstream(other) << "default,0,5\n0,0.0,-1.0\n1,-8.0,-8.0\n";
  EXPECT_THROW(controller::LongitudinalMap(accel, other), std::runtime_error);
}

TEST(VehicleModelTest, StoppingBrakeUsesTheMapWhenGiven)
{
  const VehicleModel model{frontSteerModel()};
  const auto map = testMap();
  // 5 m/s, 4.17 m out: needs 3.0 m/s^2 -> brake 0.2 in the map.
  EXPECT_NEAR(model.stoppingBrake(5.0, 25.0 / 6.0, &map), 0.2, 1e-6);
  // 5 m/s, 25 m out: needs 0.5, coasting gives 1.0 -> no brake.
  EXPECT_DOUBLE_EQ(model.stoppingBrake(5.0, 25.0, &map), 0.0);
}
