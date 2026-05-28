// Copyright 2026 Abdelrahman Eldesouky
// SPDX-License-Identifier: MIT

#include "behavior_planner/behavior_context.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "behavior_planner/route_geometry.hpp"

namespace behavior_planner
{

// BehaviorContext: update methods

void BehaviorContext::resetAvoidanceState()
{
  avoidance_latched = false;
  avoidance_permanently_blocked = false;
  avoidance_stall_ticks = 0;
  avoidance_last_fwd = 0.0;
  latched_obstacle_x = 0.0;
  latched_obstacle_y = 0.0;
  latched_obstacle_half_length = 2.25;
  latched_obstacle_forward_dist = 0.0;
}

void BehaviorContext::updateHysteresis()
{
  // Leading vehicle hysteresis.
  if (has_leading_vehicle) {
    leading_vehicle_count = std::min(
      leading_vehicle_count + 1,
      hysteresis.leading_vehicle_confirm_ticks + hysteresis.exit_hysteresis_ticks);
  } else {
    leading_vehicle_count = std::max(leading_vehicle_count - 1, 0);
  }

  stable_leading_vehicle_detected =
    leading_vehicle_count >= hysteresis.leading_vehicle_confirm_ticks;

  // Static obstacle hysteresis.
  const bool is_static = has_leading_vehicle && leading_vehicle.has_value() &&
    leading_vehicle->speed < params.static_speed_threshold;

  if (is_static) {
    static_obstacle_count = std::min(
      static_obstacle_count + 1,
      hysteresis.static_obstacle_confirm_ticks + hysteresis.exit_hysteresis_ticks);
  } else {
    static_obstacle_count = std::max(static_obstacle_count - 1, 0);
  }

  stable_static_obstacle = static_obstacle_count >= hysteresis.static_obstacle_confirm_ticks;

  // Traffic light stop hysteresis.
  const bool tl_stop =
    distance_to_traffic_light <= params.traffic_light_detection_distance &&
    (relevant_traffic_light_state == static_cast<uint8_t>(TrafficLightState::Red) ||
    relevant_traffic_light_state == static_cast<uint8_t>(TrafficLightState::Yellow));

  if (tl_stop) {
    traffic_light_count = std::min(
      traffic_light_count + 1,
      hysteresis.traffic_light_confirm_ticks + hysteresis.exit_hysteresis_ticks);
  } else {
    traffic_light_count = std::max(traffic_light_count - 1, 0);
  }

  stable_traffic_light_stop = traffic_light_count >= hysteresis.traffic_light_confirm_ticks;
}

void BehaviorContext::updateGoalReached()
{
  if (goal_reached || global_route.waypoints.empty()) {
    return;
  }

  const auto & last_wp = global_route.waypoints.back();
  if (distanceToPoint(last_wp.x, last_wp.y) < params.goal_reached_threshold) {
    goal_reached = true;
  }
}

void BehaviorContext::updateLeadingVehicle()
{
  has_leading_vehicle = false;
  leading_vehicle = std::nullopt;

  double best_fwd = std::numeric_limits<double>::max();

  for (const auto & obj : objects) {
    if (!obj.label.empty() && obj.label != "vehicle") {
      continue;
    }

    const double fwd = forwardDistanceToPoint(obj.x, obj.y);
    const double dist = distanceToPoint(obj.x, obj.y);
    const double lat = lateralDistanceToRoute(obj.x, obj.y);

    if (fwd <= 0.0) {
      continue;
    }
    if (dist > params.leading_vehicle_detection_distance) {
      continue;
    }
    if (lat > params.route_lateral_threshold) {
      continue;
    }

    if (fwd < best_fwd) {
      best_fwd = fwd;

      TrackedObject lv = obj;
      lv.forward_distance = fwd;
      lv.route_lateral_distance = lat;

      leading_vehicle = lv;
      has_leading_vehicle = true;
    }
  }
}

void BehaviorContext::updateRelevantTrafficLight()
{
  distance_to_traffic_light = std::numeric_limits<double>::max();
  relevant_traffic_light_state = static_cast<uint8_t>(TrafficLightState::Unknown);

  // Stop lines sit on the lane center; other approaches are at least a lane width away.
  static constexpr double kStopLineLateralTolerance = 1.5;
  // A line the front bumper has crossed by more than this is behind us: keep going.
  static constexpr double kPassedLineTolerance = 0.5;
  // Two lines closer than this are treated as the same line (worst state wins).
  static constexpr double kSameLineTolerance = 1.0;

  const auto ego = projectOntoRoute(
    global_route.waypoints, ego_odom.pose.pose.position.x, ego_odom.pose.pose.position.y);
  if (!ego) {
    return;
  }
  const double ego_half_length = 0.5 * params.ego_length;

  const auto statePriority = [](uint8_t state) -> int {
      switch (state) {
        case static_cast<uint8_t>(TrafficLightState::Red):
          return 3;
        case static_cast<uint8_t>(TrafficLightState::Yellow):
          return 2;
        case static_cast<uint8_t>(TrafficLightState::Green):
          return 1;
        default:
          return 0;
      }
    };

  double best_distance = std::numeric_limits<double>::max();
  int best_priority = -1;
  for (const auto & tl : traffic_lights) {
    const auto line = projectOntoRoute(global_route.waypoints, tl.stop_line_x, tl.stop_line_y);
    if (!line || line->lateral > kStopLineLateralTolerance) {
      continue;
    }
    const double distance = line->arc_length - ego->arc_length;
    if (distance - ego_half_length < -kPassedLineTolerance ||
      distance > params.traffic_light_detection_distance)
    {
      continue;
    }
    const int priority = statePriority(tl.state);
    const bool nearer_line = distance < best_distance - kSameLineTolerance;
    const bool same_line = std::abs(distance - best_distance) <= kSameLineTolerance;
    if (nearer_line || (same_line && priority > best_priority)) {
      best_distance = distance;
      best_priority = priority;
      relevant_traffic_light_state = tl.state;
    }
  }
  if (best_priority >= 0) {
    distance_to_traffic_light = best_distance;
  }
}

// BehaviorContext: query helpers

double BehaviorContext::egoYaw() const
{
  const auto & q = ego_odom.pose.pose.orientation;
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

double BehaviorContext::distanceToPoint(double px, double py) const
{
  return std::hypot(px - ego_odom.pose.pose.position.x, py - ego_odom.pose.pose.position.y);
}

double BehaviorContext::forwardDistanceToPoint(double px, double py) const
{
  const double ex = ego_odom.pose.pose.position.x;
  const double ey = ego_odom.pose.pose.position.y;
  const double yaw = egoYaw();
  return (px - ex) * std::cos(yaw) + (py - ey) * std::sin(yaw);
}

double BehaviorContext::egoSpeed() const
{
  const auto & v = ego_odom.twist.twist.linear;
  return std::hypot(v.x, v.y);
}

double BehaviorContext::lateralDistanceToRoute(double px, double py) const
{
  if (global_route.waypoints.empty()) {
    return std::numeric_limits<double>::max();
  }

  double min_dist = std::numeric_limits<double>::max();
  for (const auto & wp : global_route.waypoints) {
    const double d = std::hypot(px - wp.x, py - wp.y);
    if (d < min_dist) {
      min_dist = d;
    }
  }
  return min_dist;
}

// ConditionView

void ConditionView::setAvoidanceLatched(bool value) {ctx_.avoidance_latched = value;}

void ConditionView::setAvoidancePermanentlyBlocked(bool value)
{
  ctx_.avoidance_permanently_blocked = value;
}

void ConditionView::incrementStallTicks() {++ctx_.avoidance_stall_ticks;}

void ConditionView::resetStallTicks() {ctx_.avoidance_stall_ticks = 0;}

void ConditionView::setAvoidanceLastFwd(double fwd) {ctx_.avoidance_last_fwd = fwd;}

void ConditionView::latchObstacle(double x, double y, double half_length, double forward_dist)
{
  ctx_.latched_obstacle_x = x;
  ctx_.latched_obstacle_y = y;
  ctx_.latched_obstacle_half_length = half_length;
  ctx_.latched_obstacle_forward_dist = forward_dist;
}

void ConditionView::resetAvoidanceState() {ctx_.resetAvoidanceState();}

// ActionView

planning_msgs::msg::BehaviorCommand & ActionView::command() {return ctx_.current_command;}

const BehaviorContext::Params & ActionView::params() const {return ctx_.params;}

const std::optional<TrackedObject> & ActionView::leadingVehicle() const
{
  return ctx_.leading_vehicle;
}

double ActionView::distanceToTrafficLight() const {return ctx_.distance_to_traffic_light;}

uint8_t ActionView::relevantTrafficLightState() const {return ctx_.relevant_traffic_light_state;}

bool ActionView::stableLeadingVehicle() const {return ctx_.stable_leading_vehicle_detected;}

bool ActionView::stableTrafficLightStop() const {return ctx_.stable_traffic_light_stop;}

double ActionView::egoSpeed() const {return ctx_.egoSpeed();}

}  // namespace behavior_planner
