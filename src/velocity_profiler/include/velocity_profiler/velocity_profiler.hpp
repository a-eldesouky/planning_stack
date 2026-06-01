// Copyright 2026 Abdelrahman Eldesouky
// SPDX-License-Identifier: MIT

#ifndef VELOCITY_PROFILER__VELOCITY_PROFILER_HPP_
#define VELOCITY_PROFILER__VELOCITY_PROFILER_HPP_

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "velocity_profiler/jerk_filter.hpp"

namespace velocity_profiler
{
/**
 * @brief Internal working waypoint.
 *
 * The x/y/yaw and the local-planner constraint fields (max_velocity_mps, is_stop_point,
 * stop_reason) are copied verbatim from the incoming trajectory.
 * This stage fills velocity, acceleration, and time_from_start.
 */
struct StampedWaypoint
{
  double x{0.0};    ///< [m] in a local Cartesian frame (e.g. ENU)
  double y{0.0};    ///< [m] in a local Cartesian frame (e.g. ENU)
  double yaw{0.0};  ///< [rad] heading angle in the local frame

  double max_velocity_mps{1e6};  ///< Per-point speed cap from the local planner [m/s]
  bool is_stop_point{false};     ///< True → backward pass stops here
  std::string stop_reason{};     ///< Preserved into output for the controller

  double curvature{0.0};  ///< Estimated κ = dYaw / ds [1/m]
  double ds{0.0};         ///< Arc length step from previous waypoint [m]

  double velocity{0.0};         ///< Final target speed [m/s]
  double acceleration{0.0};     ///< Longitudinal acceleration [m/s²]
  double time_from_start{0.0};  ///< Elapsed time from first point [s]
};

/**
 * @brief Tuning parameters: loaded from YAML, no behavior state.
 */
struct ProfilerParams
{
  double cruise_speed{8.33};  ///< [m/s] = 30 km/h nominal target
  double max_speed{13.89};    ///< [m/s] = 50 km/h absolute cap

  double a_max{2.0};  ///< [m/s²] max longitudinal acceleration
  double a_dec{3.0};  ///< [m/s²] max deceleration

  double a_lat_max{2.5};                 ///< [m/s²] max lateral acceleration for curvature cap
  double min_curvature_threshold{1e-4};  ///< [1/m] ignore curvature below this
  /// [m] curvature cap uses the max |kappa| this far either side
  double curvature_window{2.0};

  double min_ds{0.01};  ///< [m] minimum arc step (numerical stability)

  bool enable_jerk_filter{true};  ///< smooth the forward/backward result with the jerk QP
  double jerk_max{1.5};           ///< [m/s³]
  double jerk_min{-1.5};          ///< [m/s³]
  double jerk_weight{0.1};        ///< smoothness weight on squared jerk
  double over_v_weight{1e4};      ///< penalty on speed above the forward/backward bound
  double over_a_weight{1e4};      ///< penalty on acceleration outside [-a_dec, a_max]
  double over_j_weight{1e3};      ///< penalty on jerk outside [jerk_min, jerk_max]
};

/**
 * @brief Acceleration the previous plan had at the ego position, and how long ago it was made.
 */
struct PreviousAccel
{
  double accel{0.0};  ///< [m/s²]
  double dt{0.1};     ///< [s] time since the previous plan
};

/**
 * @brief What generate() did, for logging.
 */
struct GenerateInfo
{
  bool jerk_filter_used{false};    ///< true when the QP result is the output
  std::string jerk_filter_status;  ///< solver status, or why the QP was skipped
};

/**
 * @brief Pure C++ velocity profiler.
 *
 * Input:  vector<StampedWaypoint> with geometry + local-planner constraints filled.
 * Output: same vector with velocity, acceleration, time_from_start filled.
 *
 * @note The only runtime context needed from outside is ego_speed (v[0]).
 *       All other constraints come from the waypoints themselves.
 */
class VelocityProfiler
{
public:
  /**
 * @brief Construct a new Velocity Profiler object
 *
 * @param params
 */
  explicit VelocityProfiler(const ProfilerParams & params);

  void setParams(const ProfilerParams & params);
  const ProfilerParams & params() const {return params_;}

  /**
   * @brief Generate velocity profile.
   *
   * @param wps           Waypoints from the local planner, with max_velocity_mps and
   *                      is_stop_point filled.
   * @param ego_speed     Current ego speed [m/s]: used as v[0] in the forward pass.
   * @param previous      Acceleration the previous plan had at the ego position, if known:
   *                      the jerk filter limits the jump from it over previous->dt.
   * @param info          Optional: filled with whether the jerk filter result was used.
   * @return              Same waypoints with velocity/acceleration/time_from_start filled.
   *
   * A single waypoint is returned with zero speed. If the jerk filter is disabled or its
   * QP fails, the forward/backward result is returned.
   *
   * @throws std::invalid_argument if wps is empty
   */
  std::vector<StampedWaypoint> generate(
    std::vector<StampedWaypoint> wps, double ego_speed,
    std::optional<PreviousAccel> previous = std::nullopt, GenerateInfo * info = nullptr) const;

private:
  void computeGeometry(std::vector<StampedWaypoint> & wps) const;

  /**
   * @brief Compute per-point speed cap.
   *
   * cap[i] = min(params.max_speed,
   *              point.max_velocity_mps,     ← from the local planner
   *              sqrt(a_lat_max / |kappa|))  ← curvature limit (added here)
   *
   * is_stop_point → cap[i] = 0.0, index recorded in stop_indices.
   */
  std::vector<double> computeSpeedCaps(
    const std::vector<StampedWaypoint> & wps, std::vector<int> & stop_indices) const;

  /**
   * @brief Perform forward pass to compute initial velocity profile.
   *
   * @param wps
   * @param caps
   * @param v0
   */
  void forwardPass(
    std::vector<StampedWaypoint> & wps, const std::vector<double> & caps, double v0) const;

  /**
   * @brief Perform backward pass to adjust velocities.
   *
   * @param wps
   * @param stop_indices
   */
  void backwardPass(
    std::vector<StampedWaypoint> & wps, const std::vector<int> & stop_indices) const;

  /**
   * @brief Replace the speeds with the jerk-filtered QP result when it solves.
   *
   * The QP is bounded by the current (forward/backward) speeds, so the result is never
   * faster than them and stops stay at zero.
   * @return true if the QP result was applied.
   */
  bool applyJerkFilter(
    std::vector<StampedWaypoint> & wps, std::optional<PreviousAccel> previous,
    std::string & status) const;

  /// Lower speeds so that v[i]^2 <= v[i-1]^2 + 2 * a_max * ds[i] for every i.
  void limitAcceleration(std::vector<StampedWaypoint> & wps) const;

  /// Lower speeds so that v[i]^2 <= v[i+1]^2 + 2 * a_dec * ds[i+1] for every i.
  void limitDeceleration(std::vector<StampedWaypoint> & wps) const;

  /**
   * @brief Fill time_from_start based on velocity and ds.
   *
   * @param wps
   */
  void assignTimings(std::vector<StampedWaypoint> & wps) const;

  /**
   * @brief Validate params_ for sanity (e.g. non-negative, max_speed > cruise_speed, etc.).
   *
   */
  void validateParams() const;

  ProfilerParams params_;
};

}  // namespace velocity_profiler

#endif  // VELOCITY_PROFILER__VELOCITY_PROFILER_HPP_
