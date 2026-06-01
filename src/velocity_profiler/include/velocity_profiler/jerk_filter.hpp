// Copyright 2026 Abdelrahman Eldesouky
// SPDX-License-Identifier: MIT

#ifndef VELOCITY_PROFILER__JERK_FILTER_HPP_
#define VELOCITY_PROFILER__JERK_FILTER_HPP_

#include <optional>
#include <string>
#include <vector>

namespace velocity_profiler
{

/**
 * @brief Tuning of the jerk-filtered QP smoother.
 */
struct JerkFilterParams
{
  double a_max{2.0};      ///< [m/s²] max acceleration (soft)
  double a_dec{3.0};      ///< [m/s²] max deceleration, positive (soft)
  double jerk_max{1.5};   ///< [m/s³] max jerk (soft)
  double jerk_min{-1.5};  ///< [m/s³] min jerk, negative (soft)

  double jerk_weight{0.1};      ///< weight on the squared jerk (smoothness)
  double over_v_weight{1e4};    ///< weight on speed above the upper bound
  double over_a_weight{1e4};    ///< weight on acceleration outside its limits
  double over_j_weight{1e3};    ///< weight on jerk outside its limits
  int max_iterations{4000};     ///< OSQP iteration cap
};

/**
 * @brief Result of jerkFilter(). velocity/acceleration are empty when success is false.
 */
struct JerkFilterResult
{
  bool success{false};
  std::vector<double> velocity;      ///< [m/s] per point
  std::vector<double> acceleration;  ///< [m/s²] per point, over the segment to the next point
  std::string status;                ///< solver status, for logging
};

/**
 * @brief Smooth a speed profile under jerk limits.
 *
 * Solves a QP in b_i = v_i^2 and a_i (OSQP) with b_{i+1} - b_i = 2 a_i ds_i:
 * maximize the speed, penalize squared jerk, keep b_i <= v_max_i^2, keep acceleration and
 * jerk inside their limits (soft, heavily weighted slack), b_0 = v_max_0^2, and b_i = 0
 * wherever v_max_i is 0 (stops are hard). Jerk is approximated as
 * (a_{i+1} - a_i) * v_ref / ds_i with v_ref taken from v_max.
 *
 * The problem is always feasible when v_max itself is a feasible profile (it is the
 * forward/backward pass result), so a failure means a numerical problem.
 *
 * @param v_max            Upper bound per point [m/s]; v_max[0] is the start speed.
 * @param segment_lengths  Distance from point i to i + 1 [m], size v_max.size() - 1.
 * @param initial_accel    Acceleration the previous plan had at the start point, if known
 *                         [m/s²]. (a_0 - initial_accel) / initial_accel_dt is limited like
 *                         any other jerk, so successive plans join up.
 * @param initial_accel_dt Time since that previous plan [s].
 * @param params           Limits and weights.
 */
JerkFilterResult jerkFilter(
  const std::vector<double> & v_max, const std::vector<double> & segment_lengths,
  std::optional<double> initial_accel, double initial_accel_dt, const JerkFilterParams & params);

}  // namespace velocity_profiler

#endif  // VELOCITY_PROFILER__JERK_FILTER_HPP_
