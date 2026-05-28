// Copyright 2026 Abdelrahman Eldesouky
// SPDX-License-Identifier: MIT

#ifndef BEHAVIOR_PLANNER__CONSTRAINTS_HPP_
#define BEHAVIOR_PLANNER__CONSTRAINTS_HPP_

#include <string>

#include "planning_msgs/msg/behavior_command.hpp"
#include "planning_msgs/msg/stop_constraint.hpp"

namespace behavior_planner
{
namespace constraints
{

/// Reasons for a speed limit in BehaviorCommand.reason. Stop reasons are the
/// REASON_* constants of planning_msgs/StopConstraint, shared with the local planner.
constexpr const char * kSpeedLimit = "speed_limit";
constexpr const char * kAvoidance = "avoidance";

/**
 * @brief Reset a command to "lane follow at the nominal speed, no stops".
 *
 * Called before every behavior tree tick; the tree then only tightens it.
 */
void reset(planning_msgs::msg::BehaviorCommand & cmd, double nominal_speed);

/**
 * @brief Lower the speed limit to `limit` if it is tighter than the current one.
 *
 * Limits only ever combine by taking the minimum, so the order in which
 * behaviors apply them does not matter.
 */
void limitSpeed(
  planning_msgs::msg::BehaviorCommand & cmd, double limit, const std::string & reason);

/// Append a stop `distance` metres ahead of the ego center (clamped at 0).
void addStop(
  planning_msgs::msg::BehaviorCommand & cmd, double distance, const std::string & reason);

/// Set `cmd.reason` to the binding constraint: the nearest stop if any, else the speed limit.
void finalizeReason(planning_msgs::msg::BehaviorCommand & cmd);

/**
 * @brief Yellow-light dilemma zone: stop only if the ego can stop before the line comfortably.
 *
 * @param ego_speed            Current speed [m/s].
 * @param distance_to_line     Distance from the ego center to the stop line [m].
 * @param comfortable_decel    Deceleration considered acceptable for a yellow light [m/s^2].
 * @return True when v^2 / (2 * decel) <= distance, i.e. stopping is comfortable.
 */
bool shouldStopForYellow(double ego_speed, double distance_to_line, double comfortable_decel);

/// Result of the lead-vehicle (time-gap following) rule.
struct LeadConstraint
{
  bool stop{false};           ///< True when a stop behind the leader applies.
  double stop_distance{0.0};  ///< Where the ego center must stop at the latest [m].
  bool limit_speed{false};    ///< True when a following speed limit applies.
  double speed_limit{0.0};    ///< Speed limit to apply when `limit_speed` is true [m/s].
};

/// Tuning of the lead-vehicle rule.
struct FollowParams
{
  double standstill_gap{3.0};          ///< Bumper-to-bumper gap kept at standstill [m].
  double time_gap{1.5};                ///< Desired time headway [s].
  double static_speed_threshold{0.5};  ///< Below this speed the leader counts as stopped [m/s].
  double gap_gain{0.3};                ///< Speed added per metre of gap above the desired [1/s].
  double reaction_time{0.5};           ///< RSS response time [s].
  double ego_brake_decel{3.0};         ///< Braking the ego is assumed to manage [m/s^2].
  double leader_brake_decel{8.0};      ///< Hardest braking assumed for the leader [m/s^2].
};

/**
 * @brief Gap below which the ego could not stop behind a leader braking at its hardest.
 *
 * RSS longitudinal distance: v_e * rho + v_e^2 / (2 a_ego) - v_l^2 / (2 a_lead) plus the
 * standstill gap, never less than the standstill gap.
 */
double safeFollowingGap(double ego_speed, double leader_speed, const FollowParams & p);

/**
 * @brief Constant time-gap following.
 *
 * A stopped leader gets a stop point `standstill_gap` behind it. A moving leader is
 * followed by speed instead: limit = leader_speed + gap_gain * (gap - desired_gap), with
 * desired_gap = standstill_gap + time_gap * ego_speed, so the gap converges to the time gap.
 * A stop behind a moving leader is added only once the gap is below safeFollowingGap().
 * (With a stop behind a moving leader at all times, the profile capped the speed at what
 * still allowed stopping there, and the gap settled at 11-13 m instead of 9 m at 4 m/s.)
 *
 * @param leader_center_distance  Forward distance from the ego center to the leader center [m].
 * @param leader_half_length      Half of the leader's length [m].
 * @param ego_half_length         Half of the ego's length [m].
 * @param leader_speed            Leader speed [m/s].
 * @param ego_speed               Ego speed [m/s].
 * @param p                       Gaps, gains and braking assumptions.
 */
LeadConstraint leadVehicleConstraint(
  double leader_center_distance, double leader_half_length, double ego_half_length,
  double leader_speed, double ego_speed, const FollowParams & p);

}  // namespace constraints
}  // namespace behavior_planner

#endif  // BEHAVIOR_PLANNER__CONSTRAINTS_HPP_
