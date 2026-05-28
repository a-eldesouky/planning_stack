// Copyright 2026 Abdelrahman Eldesouky
// SPDX-License-Identifier: MIT

#include "behavior_planner/actions.hpp"

#include <algorithm>
#include <utility>

#include <rclcpp/logging.hpp>
#include "behavior_planner/behavior_context.hpp"
#include "behavior_planner/constraints.hpp"

namespace behavior_planner
{

using planning_msgs::msg::BehaviorCommand;
using planning_msgs::msg::StopConstraint;

RequestAvoidance::RequestAvoidance(
  const std::string & name, const BT::NodeConfig & config, std::shared_ptr<BehaviorContext> ctx,
  rclcpp::Logger logger, rclcpp::Clock::SharedPtr clock)
: ActionBase(name, config, std::move(ctx), logger, std::move(clock))
{
}

BT::NodeStatus RequestAvoidance::tick()
{
  auto & cmd = view_.command();
  cmd.maneuver = BehaviorCommand::MANEUVER_AVOID_OBSTACLE;
  constraints::limitSpeed(cmd, view_.params().avoidance_speed, constraints::kAvoidance);

  if (view_.leadingVehicle().has_value()) {
    RCLCPP_INFO_THROTTLE(
      logger_, *clock_, 2000, "[RequestAvoidance] obstacle at (%.1f, %.1f) fwd=%.2f m",
      view_.leadingVehicle()->x, view_.leadingVehicle()->y,
      view_.leadingVehicle()->forward_distance);
  }
  return BT::NodeStatus::SUCCESS;
}

KeepLane::KeepLane(
  const std::string & name, const BT::NodeConfig & config, std::shared_ptr<BehaviorContext> ctx,
  rclcpp::Logger logger, rclcpp::Clock::SharedPtr clock)
: ActionBase(name, config, std::move(ctx), logger, std::move(clock))
{
}

BT::NodeStatus KeepLane::tick()
{
  view_.command().maneuver = BehaviorCommand::MANEUVER_LANE_FOLLOW;
  return BT::NodeStatus::SUCCESS;
}

ApplyTrafficLightConstraint::ApplyTrafficLightConstraint(
  const std::string & name, const BT::NodeConfig & config, std::shared_ptr<BehaviorContext> ctx,
  rclcpp::Logger logger, rclcpp::Clock::SharedPtr clock)
: ActionBase(name, config, std::move(ctx), logger, std::move(clock))
{
}

BT::NodeStatus ApplyTrafficLightConstraint::tick()
{
  if (!view_.stableTrafficLightStop()) {
    return BT::NodeStatus::SUCCESS;
  }

  const auto & p = view_.params();
  const double line_distance = view_.distanceToTrafficLight();
  // Hysteresis can keep the stop alive a few ticks after the light is gone.
  if (line_distance > p.traffic_light_detection_distance) {
    return BT::NodeStatus::SUCCESS;
  }

  // Stop the front bumper stop_line_margin short of the line. The command carries
  // distances for the ego center, hence the half length.
  const double stop_distance = line_distance - 0.5 * p.ego_length - p.stop_line_margin;
  const bool is_yellow =
    view_.relevantTrafficLightState() == static_cast<uint8_t>(TrafficLightState::Yellow);
  if (
    is_yellow && !constraints::shouldStopForYellow(
      view_.egoSpeed(), stop_distance, p.yellow_stop_decel))
  {
    RCLCPP_INFO_THROTTLE(
      logger_, *clock_, 2000,
      "[TrafficLight] yellow %.1f m ahead, too close to stop at %.1f m/s: proceeding",
      stop_distance, view_.egoSpeed());
    return BT::NodeStatus::SUCCESS;
  }

  constraints::addStop(view_.command(), stop_distance, StopConstraint::REASON_TRAFFIC_LIGHT);
  RCLCPP_INFO_THROTTLE(
    logger_, *clock_, 2000, "[TrafficLight] stop line %.1f m ahead, stop in %.1f m (state=%u)",
    line_distance, stop_distance, view_.relevantTrafficLightState());
  return BT::NodeStatus::SUCCESS;
}

ApplyLeadVehicleConstraint::ApplyLeadVehicleConstraint(
  const std::string & name, const BT::NodeConfig & config, std::shared_ptr<BehaviorContext> ctx,
  rclcpp::Logger logger, rclcpp::Clock::SharedPtr clock)
: ActionBase(name, config, std::move(ctx), logger, std::move(clock))
{
}

BT::NodeStatus ApplyLeadVehicleConstraint::tick()
{
  auto & cmd = view_.command();
  // While avoiding, the leading object is the obstacle being passed: do not stop behind it.
  if (cmd.maneuver == BehaviorCommand::MANEUVER_AVOID_OBSTACLE) {
    return BT::NodeStatus::SUCCESS;
  }
  if (!view_.stableLeadingVehicle() || !view_.leadingVehicle().has_value()) {
    return BT::NodeStatus::SUCCESS;
  }

  const auto & lead = *view_.leadingVehicle();
  const auto & p = view_.params();
  constraints::FollowParams fp;
  fp.standstill_gap = p.standstill_gap;
  fp.time_gap = p.time_gap;
  fp.static_speed_threshold = p.static_speed_threshold;
  fp.gap_gain = p.follow_gap_gain;
  fp.reaction_time = p.follow_reaction_time;
  fp.ego_brake_decel = p.follow_ego_brake_decel;
  fp.leader_brake_decel = p.follow_leader_brake_decel;
  const auto c = constraints::leadVehicleConstraint(
    lead.forward_distance, lead.half_length, 0.5 * p.ego_length, lead.speed, view_.egoSpeed(),
    fp);

  if (c.stop) {
    constraints::addStop(cmd, c.stop_distance, StopConstraint::REASON_LEAD_VEHICLE);
  }
  if (c.limit_speed) {
    constraints::limitSpeed(cmd, c.speed_limit, StopConstraint::REASON_LEAD_VEHICLE);
  }

  RCLCPP_DEBUG(
    logger_, "[LeadVehicle] fwd=%.2f m speed=%.2f m/s -> %s%.2f m, speed limit %.2f m/s",
    lead.forward_distance, lead.speed, c.stop ? "stop in " : "no stop, stop would be ",
    c.stop_distance, c.limit_speed ? c.speed_limit : -1.0);
  return BT::NodeStatus::SUCCESS;
}

}  // namespace behavior_planner
