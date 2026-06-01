// Copyright 2026 Abdelrahman Eldesouky
// SPDX-License-Identifier: MIT

#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <vector>

#include "velocity_profiler/velocity_profiler.hpp"

namespace
{

using velocity_profiler::ProfilerParams;
using velocity_profiler::StampedWaypoint;
using velocity_profiler::VelocityProfiler;

constexpr double kTol = 1e-6;

// Straight path along +x with constant spacing.
std::vector<StampedWaypoint> straightPath(std::size_t n, double spacing)
{
  std::vector<StampedWaypoint> wps(n);
  for (std::size_t i = 0; i < n; ++i) {
    wps[i].x = static_cast<double>(i) * spacing;
    wps[i].y = 0.0;
    wps[i].yaw = 0.0;
  }
  return wps;
}

// Straight approach followed by a constant-radius left arc.
std::vector<StampedWaypoint> straightThenArc(
  std::size_t n_straight, std::size_t n_arc, double spacing, double radius)
{
  std::vector<StampedWaypoint> wps = straightPath(n_straight, spacing);
  const double x0 = wps.back().x;
  const double dtheta = spacing / radius;
  for (std::size_t k = 1; k <= n_arc; ++k) {
    const double theta = static_cast<double>(k) * dtheta;
    StampedWaypoint wp;
    wp.x = x0 + radius * std::sin(theta);
    wp.y = radius * (1.0 - std::cos(theta));
    wp.yaw = theta;
    wps.push_back(wp);
  }
  return wps;
}

// Longitudinal acceleration implied by consecutive speeds over the profiler's ds.
double impliedAccel(const StampedWaypoint & prev, const StampedWaypoint & curr)
{
  return (curr.velocity * curr.velocity - prev.velocity * prev.velocity) / (2.0 * curr.ds);
}

void expectWithinAccelLimits(const std::vector<StampedWaypoint> & out, const ProfilerParams & p)
{
  for (std::size_t i = 1; i < out.size(); ++i) {
    const double a = impliedAccel(out[i - 1], out[i]);
    EXPECT_LE(a, p.a_max + kTol) << "a_max exceeded between points " << i - 1 << " and " << i;
    EXPECT_GE(a, -p.a_dec - kTol) << "a_dec exceeded between points " << i - 1 << " and " << i;
  }
}

// Largest |jerk| in time, from the per-segment accelerations and the timing, over points
// moving faster than v_min (at standstill the time step degenerates).
double maxJerk(const std::vector<StampedWaypoint> & out, double v_min = 0.5)
{
  double j_max = 0.0;
  for (std::size_t i = 1; i + 1 < out.size(); ++i) {
    const double a0 = impliedAccel(out[i - 1], out[i]);
    const double a1 = impliedAccel(out[i], out[i + 1]);
    const double dt = 0.5 * (out[i + 1].time_from_start - out[i - 1].time_from_start);
    if (dt > 1e-3 && out[i].velocity > v_min) {
      j_max = std::max(j_max, std::abs(a1 - a0) / dt);
    }
  }
  return j_max;
}

ProfilerParams withoutJerkFilter()
{
  ProfilerParams p;
  p.enable_jerk_filter = false;
  return p;
}

}  // namespace

TEST(VelocityProfiler, EmptyInputThrows)
{
  const VelocityProfiler profiler{ProfilerParams{}};
  EXPECT_THROW(profiler.generate({}, 0.0), std::invalid_argument);
}

TEST(VelocityProfiler, SinglePointIsZeroSpeed)
{
  const VelocityProfiler profiler{ProfilerParams{}};
  const auto out = profiler.generate(straightPath(1, 1.0), 5.0);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_DOUBLE_EQ(out[0].velocity, 0.0);
}

TEST(VelocityProfiler, InvalidParamsThrow)
{
  ProfilerParams p;
  p.min_ds = 0.0;
  EXPECT_THROW(VelocityProfiler{p}, std::invalid_argument);

  p = ProfilerParams{};
  p.cruise_speed = p.max_speed + 1.0;
  EXPECT_THROW(VelocityProfiler{p}, std::invalid_argument);

  p = ProfilerParams{};
  p.a_dec = -1.0;
  EXPECT_THROW(VelocityProfiler{p}, std::invalid_argument);
}

TEST(VelocityProfiler, AcceleratesFromRestToCruiseWithinLimits)
{
  const ProfilerParams p;
  const VelocityProfiler profiler{p};
  const auto out = profiler.generate(straightPath(100, 1.0), 0.0);

  EXPECT_DOUBLE_EQ(out.front().velocity, 0.0);
  EXPECT_NEAR(out.back().velocity, p.cruise_speed, 1e-3);
  for (const auto & wp : out) {
    EXPECT_LE(wp.velocity, p.cruise_speed + kTol);
    EXPECT_GE(wp.velocity, 0.0);
  }
  expectWithinAccelLimits(out, p);
}

TEST(VelocityProfiler, StopsAtStopPointAndStaysStopped)
{
  const ProfilerParams p;
  const VelocityProfiler profiler{p};
  auto wps = straightPath(60, 1.0);
  constexpr std::size_t kStop = 40;
  wps[kStop].is_stop_point = true;

  const auto out = profiler.generate(wps, p.cruise_speed);

  for (std::size_t i = kStop; i < out.size(); ++i) {
    EXPECT_DOUBLE_EQ(out[i].velocity, 0.0) << "nonzero speed at or past stop, index " << i;
  }
  expectWithinAccelLimits(out, p);
}

// Regression (seen in CARLA): a short window that accelerates and then brakes for a
// nearby stop. The former jerk pass lowered the point next to the car to 0 m/s, a
// phantom stop that left the car stuck 1.7 m behind a queued vehicle.
TEST(VelocityProfiler, NoPhantomStopBeforeANearbyStop)
{
  const ProfilerParams p;
  const VelocityProfiler profiler{p};
  auto wps = straightPath(6, 0.36);  // stop 1.8 m ahead, points every 0.36 m
  wps.back().is_stop_point = true;

  const auto out = profiler.generate(wps, 0.1);

  for (std::size_t i = 1; i + 1 < out.size(); ++i) {
    EXPECT_GT(out[i].velocity, 0.3) << "speed collapsed before the stop at index " << i;
  }
  EXPECT_DOUBLE_EQ(out.back().velocity, 0.0);
  expectWithinAccelLimits(out, p);
}

// The car lags the path, so the curve cap must still hold just after the curve ends.
// Without it the profile accelerated at turn exit while the car was still turning.
TEST(VelocityProfiler, CurveCapExtendsPastTheCurveEnd)
{
  ProfilerParams p;
  p.curvature_window = 2.0;
  const VelocityProfiler profiler{p};
  constexpr double kRadius = 8.0;
  auto wps = straightThenArc(5, 12, 0.5, kRadius);        // arc ends at index 16
  const auto tail = straightPath(10, 0.5);
  const double x0 = wps.back().x;
  const double y0 = wps.back().y;
  const double yaw = wps.back().yaw;
  for (std::size_t k = 1; k < tail.size(); ++k) {
    StampedWaypoint wp;
    wp.x = x0 + tail[k].x * std::cos(yaw);
    wp.y = y0 + tail[k].x * std::sin(yaw);
    wp.yaw = yaw;
    wps.push_back(wp);
  }
  const auto out = profiler.generate(wps, 0.5 * std::sqrt(p.a_lat_max * kRadius));

  const double v_curve = std::sqrt(p.a_lat_max * kRadius);
  const std::size_t one_metre_after = 16 + 2;
  EXPECT_LE(out[one_metre_after].velocity, v_curve + 0.05)
    << "speed rose above the curve limit 1 m after the curve";
}

TEST(VelocityProfiler, RespectsPerPointSpeedCap)
{
  const ProfilerParams p;
  const VelocityProfiler profiler{p};
  auto wps = straightPath(80, 1.0);
  for (std::size_t i = 50; i < 60; ++i) {
    wps[i].max_velocity_mps = 3.0;
  }

  const auto out = profiler.generate(wps, p.cruise_speed);

  for (std::size_t i = 50; i < 60; ++i) {
    EXPECT_LE(out[i].velocity, 3.0 + kTol) << "cap violated at index " << i;
  }
  // The slow-down into the capped zone must be a feasible ramp, not a step.
  expectWithinAccelLimits(out, p);
}

TEST(VelocityProfiler, CurvatureLimitsLateralAcceleration)
{
  const ProfilerParams p;
  const VelocityProfiler profiler{p};
  constexpr double kRadius = 8.0;
  const auto out = profiler.generate(straightThenArc(40, 30, 1.0, kRadius), p.cruise_speed);

  // Well inside the arc the curvature estimate is exact, so lateral accel must hold.
  const double v_curve = std::sqrt(p.a_lat_max * kRadius);
  for (std::size_t i = 45; i < out.size(); ++i) {
    EXPECT_LE(out[i].velocity, v_curve + 1e-3) << "lateral limit violated at index " << i;
  }
  // Entering the curve from cruise speed must be a feasible braking ramp.
  expectWithinAccelLimits(out, p);
}

TEST(VelocityProfiler, HighEgoSpeedIntoShortStopStaysWithinBrakingLimit)
{
  const ProfilerParams p;
  const VelocityProfiler profiler{p};
  auto wps = straightPath(30, 0.5);
  wps[20].is_stop_point = true;

  const auto out = profiler.generate(wps, p.cruise_speed);
  expectWithinAccelLimits(out, p);
}

TEST(VelocityProfiler, TimeFromStartIsMonotonic)
{
  const ProfilerParams p;
  const VelocityProfiler profiler{p};
  const auto out = profiler.generate(straightThenArc(40, 30, 1.0, 10.0), 2.0);

  for (std::size_t i = 1; i < out.size(); ++i) {
    EXPECT_GE(out[i].time_from_start, out[i - 1].time_from_start);
  }
}

// The profiler re-plans from the ego every cycle. When the window starts inside a curve,
// the speed allowed at the ego's own position must already include the curvature limit.
TEST(VelocityProfiler, WindowStartingInsideCurveIsCapped)
{
  const ProfilerParams p;
  const VelocityProfiler profiler{p};
  constexpr double kRadius = 8.0;
  std::vector<StampedWaypoint> arc;
  for (int i = 0; i < 20; ++i) {
    const double th = static_cast<double>(i) / kRadius;
    StampedWaypoint wp;
    wp.x = kRadius * std::sin(th);
    wp.y = kRadius * (1.0 - std::cos(th));
    wp.yaw = th;
    arc.push_back(wp);
  }

  const auto out = profiler.generate(arc, p.cruise_speed);
  const double v_curve = std::sqrt(p.a_lat_max * kRadius);
  for (std::size_t i = 0; i < out.size(); ++i) {
    EXPECT_LE(out[i].velocity, v_curve + 1e-3) << "point " << i;
  }
}

// ---------------------------------------------------------------------------
// Jerk filter (QP on top of the forward/backward profile)
// ---------------------------------------------------------------------------

// Jerk tolerance: the QP limits a discrete approximation of jerk, the tests measure it in time.
constexpr double kJerkTol = 1.1;

TEST(VelocityProfilerJerkFilter, BoundsJerkFromRestToCruise)
{
  const ProfilerParams p;
  const VelocityProfiler profiler{p};
  velocity_profiler::GenerateInfo info;
  const auto out = profiler.generate(straightPath(60, 0.5), 0.0, std::nullopt, &info);

  ASSERT_TRUE(info.jerk_filter_used) << info.jerk_filter_status;
  EXPECT_LE(maxJerk(out), p.jerk_max * kJerkTol);
  EXPECT_NEAR(out.back().velocity, p.cruise_speed, 1e-2);
  expectWithinAccelLimits(out, p);

  // Without the filter the same window has a jerk an order of magnitude higher.
  const auto raw = VelocityProfiler{withoutJerkFilter()}.generate(straightPath(60, 0.5), 0.0);
  EXPECT_GT(maxJerk(raw), 5.0 * p.jerk_max);
}

TEST(VelocityProfilerJerkFilter, BoundsJerkIntoAStopAndStillStops)
{
  const ProfilerParams p;
  const VelocityProfiler profiler{p};
  auto wps = straightPath(60, 0.5);
  constexpr std::size_t kStop = 40;  // 20 m ahead
  wps[kStop].is_stop_point = true;

  velocity_profiler::GenerateInfo info;
  const auto out = profiler.generate(wps, 8.0, std::nullopt, &info);

  ASSERT_TRUE(info.jerk_filter_used) << info.jerk_filter_status;
  EXPECT_LE(maxJerk(out), p.jerk_max * kJerkTol);
  for (std::size_t i = kStop; i < out.size(); ++i) {
    EXPECT_DOUBLE_EQ(out[i].velocity, 0.0) << "nonzero speed at or past stop, index " << i;
  }
  expectWithinAccelLimits(out, p);
}

// The QP only ever slows the forward/backward profile down: every cap and stop it
// guarantees still holds.
TEST(VelocityProfilerJerkFilter, NeverFasterThanForwardBackwardProfile)
{
  auto wps = straightThenArc(30, 30, 0.5, 10.0);
  for (std::size_t i = 10; i < 20; ++i) {
    wps[i].max_velocity_mps = 3.0;
  }
  wps[55].is_stop_point = true;

  const auto raw = VelocityProfiler{withoutJerkFilter()}.generate(wps, 6.0);
  const auto out = VelocityProfiler{ProfilerParams{}}.generate(wps, 6.0);

  ASSERT_EQ(raw.size(), out.size());
  for (std::size_t i = 0; i < out.size(); ++i) {
    EXPECT_LE(out[i].velocity, raw[i].velocity + kTol) << "index " << i;
  }
}

// A plan that starts while the previous one was braking keeps braking at first, instead of
// stepping straight to full acceleration.
TEST(VelocityProfilerJerkFilter, JoinsThePreviousPlansAcceleration)
{
  const ProfilerParams p;
  const VelocityProfiler profiler{p};
  const auto wps = straightPath(60, 0.5);

  const auto anchored =
    profiler.generate(wps, 5.0, velocity_profiler::PreviousAccel{-2.0, 0.1});
  const auto free = profiler.generate(wps, 5.0);

  EXPECT_LT(impliedAccel(anchored[0], anchored[1]), 0.0);
  EXPECT_GT(impliedAccel(free[0], free[1]), 0.0);
  EXPECT_LE(maxJerk(anchored), p.jerk_max * kJerkTol);
}

// Closed loop, as in the node: re-plan every 0.1 s from where the car is, anchored to the
// previous plan. The acceleration must change by at most jerk_max per second between plans,
// yet still build up to near a_max (an anchor scaled by segment length instead of replan
// time once held it under 0.6 m/s² in CARLA).
TEST(VelocityProfilerJerkFilter, RecedingHorizonBuildsUpAccelerationAtTheJerkLimit)
{
  const ProfilerParams p;
  const VelocityProfiler profiler{p};
  constexpr double kDt = 0.1;

  double s = 0.0;
  double v = 0.0;
  std::optional<velocity_profiler::PreviousAccel> prev;
  double a_last = 0.0;
  double a_peak = 0.0;
  for (int step = 0; step < 50; ++step) {
    auto wps = straightPath(60, 0.5);
    for (auto & wp : wps) {
      wp.x += s;
    }
    const auto out = profiler.generate(wps, v, prev);
    const double a = impliedAccel(out[0], out[1]);
    // Arriving at cruise the hard speed cap clips the tail of the ramp (one step of about
    // 0.24 m/s², i.e. 2.4 m/s³): the cap wins over jerk by design.
    const bool at_cap = out[1].velocity > p.cruise_speed - 0.05;
    if (step > 0 && !at_cap) {
      EXPECT_LE(std::abs(a - a_last), p.jerk_max * kDt * kJerkTol + 1e-3) << "step " << step;
    }
    a_last = a;
    a_peak = std::max(a_peak, a);
    v = std::max(0.0, v + a * kDt);
    s += v * kDt;
    prev = velocity_profiler::PreviousAccel{a, kDt};
  }
  EXPECT_GT(a_peak, 0.75 * p.a_max) << "acceleration never built up";
  EXPECT_GT(v, 0.75 * p.cruise_speed) << "did not get near cruise in 5 s";
}

TEST(VelocityProfilerJerkFilter, DisabledFilterReportsIt)
{
  const VelocityProfiler profiler{withoutJerkFilter()};
  velocity_profiler::GenerateInfo info;
  profiler.generate(straightPath(20, 0.5), 2.0, std::nullopt, &info);
  EXPECT_FALSE(info.jerk_filter_used);
  EXPECT_EQ(info.jerk_filter_status, "disabled");
}

// The forward/backward profile on its own (the fallback when the QP fails) still meets
// every hard limit.
TEST(VelocityProfilerJerkFilter, FallbackProfileMeetsLimits)
{
  const ProfilerParams p = withoutJerkFilter();
  auto wps = straightPath(60, 1.0);
  wps[40].is_stop_point = true;
  const auto out = VelocityProfiler{p}.generate(wps, p.cruise_speed);
  for (std::size_t i = 40; i < out.size(); ++i) {
    EXPECT_DOUBLE_EQ(out[i].velocity, 0.0);
  }
  expectWithinAccelLimits(out, p);
}

TEST(VelocityProfilerJerkFilter, InvalidJerkParamsThrow)
{
  ProfilerParams p;
  p.jerk_max = 0.0;
  EXPECT_THROW(VelocityProfiler{p}, std::invalid_argument);
  p = ProfilerParams{};
  p.jerk_min = 0.5;
  EXPECT_THROW(VelocityProfiler{p}, std::invalid_argument);
}
