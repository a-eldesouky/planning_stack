// Copyright 2026 Abdelrahman Eldesouky
// SPDX-License-Identifier: MIT

#include "behavior_planner/constraints.hpp"

#include <algorithm>

namespace behavior_planner
{
namespace constraints
{

using planning_msgs::msg::BehaviorCommand;

void reset(BehaviorCommand & cmd, double nominal_speed)
{
  cmd.maneuver = BehaviorCommand::MANEUVER_LANE_FOLLOW;
  cmd.speed_limit = static_cast<float>(std::max(nominal_speed, 0.0));
  cmd.stops.clear();
  cmd.reason = kSpeedLimit;
}

void limitSpeed(BehaviorCommand & cmd, double limit, const std::string & reason)
{
  const auto clamped = static_cast<float>(std::max(limit, 0.0));
  if (clamped < cmd.speed_limit) {
    cmd.speed_limit = clamped;
    cmd.reason = reason;
  }
}

void addStop(BehaviorCommand & cmd, double distance, const std::string & reason)
{
  planning_msgs::msg::StopConstraint stop;
  stop.distance = static_cast<float>(std::max(distance, 0.0));
  stop.reason = reason;
  cmd.stops.push_back(stop);
}

void finalizeReason(BehaviorCommand & cmd)
{
  if (cmd.stops.empty()) {
    return;
  }
  const auto nearest = std::min_element(
    cmd.stops.begin(), cmd.stops.end(),
    [](const auto & a, const auto & b) {return a.distance < b.distance;});
  cmd.reason = nearest->reason;
}

bool shouldStopForYellow(double ego_speed, double distance_to_line, double comfortable_decel)
{
  if (comfortable_decel <= 0.0) {
    return true;
  }
  const double stopping_distance = ego_speed * ego_speed / (2.0 * comfortable_decel);
  return stopping_distance <= distance_to_line;
}

double safeFollowingGap(double ego_speed, double leader_speed, const FollowParams & p)
{
  const double ve = std::max(ego_speed, 0.0);
  const double vl = std::max(leader_speed, 0.0);
  const double d = ve * p.reaction_time + ve * ve / (2.0 * p.ego_brake_decel) -
    vl * vl / (2.0 * p.leader_brake_decel);
  return p.standstill_gap + std::max(d, 0.0);
}

LeadConstraint leadVehicleConstraint(
  double leader_center_distance, double leader_half_length, double ego_half_length,
  double leader_speed, double ego_speed, const FollowParams & p)
{
  const double bumper_gap = leader_center_distance - leader_half_length - ego_half_length;

  LeadConstraint out;
  out.stop_distance = std::max(bumper_gap - p.standstill_gap, 0.0);

  if (leader_speed < p.static_speed_threshold) {
    out.stop = true;
    return out;
  }

  const double desired_gap = p.standstill_gap + p.time_gap * std::max(ego_speed, 0.0);
  out.limit_speed = true;
  out.speed_limit = std::max(leader_speed + p.gap_gain * (bumper_gap - desired_gap), 0.0);
  out.stop = bumper_gap < safeFollowingGap(ego_speed, leader_speed, p);
  return out;
}

}  // namespace constraints
}  // namespace behavior_planner
