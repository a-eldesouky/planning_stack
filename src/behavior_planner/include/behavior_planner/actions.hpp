// Copyright 2026 Abdelrahman Eldesouky
// SPDX-License-Identifier: MIT

#ifndef BEHAVIOR_PLANNER__ACTIONS_HPP_
#define BEHAVIOR_PLANNER__ACTIONS_HPP_

#include <behaviortree_cpp/behavior_tree.h>

#include <memory>
#include <string>
#include <utility>

#include <rclcpp/clock.hpp>
#include <rclcpp/rclcpp.hpp>
#include "behavior_planner/behavior_context.hpp"

namespace behavior_planner
{

/**
 * @brief Base class for synchronous behavior tree action nodes.
 *
 * Stores the shared behavior context, ROS logger, and clock used by all
 * behavior planner action nodes.
 */
class ActionBase : public BT::SyncActionNode
{
public:
  /**
   * @param name BehaviorTree.CPP node name.
   * @param config BehaviorTree.CPP node configuration.
   * @param ctx Shared behavior context containing planner state and the command.
   * @param logger ROS 2 logger used by the action node.
   * @param clock ROS 2 clock used for throttled logging.
   */
  ActionBase(
    const std::string & name, const BT::NodeConfig & config, std::shared_ptr<BehaviorContext> ctx,
    rclcpp::Logger logger, rclcpp::Clock::SharedPtr clock)
  : BT::SyncActionNode(name, config),
    ctx_(std::move(ctx)),
    view_(*ctx_),
    logger_(logger),
    clock_(std::move(clock))
  {
  }

  /// The action nodes use the shared context directly and expose no ports.
  static BT::PortsList providedPorts() {return {};}

protected:
  std::shared_ptr<BehaviorContext> ctx_;  ///< Kept alive; use view_ in tick() implementations.
  ActionView view_;                       ///< Narrow interface: write current_command, read inputs.
  rclcpp::Logger logger_;
  rclcpp::Clock::SharedPtr clock_;
};

/**
 * @brief Lateral maneuver: avoid the static obstacle ahead.
 *
 * Sets the maneuver to MANEUVER_AVOID_OBSTACLE and limits speed to avoidance_speed.
 */
class RequestAvoidance : public ActionBase
{
public:
  RequestAvoidance(
    const std::string & name, const BT::NodeConfig & config, std::shared_ptr<BehaviorContext> ctx,
    rclcpp::Logger logger, rclcpp::Clock::SharedPtr clock);

  /// @return Always SUCCESS.
  BT::NodeStatus tick() override;
};

/**
 * @brief Lateral maneuver: keep the lane (the default when avoidance is not chosen).
 */
class KeepLane : public ActionBase
{
public:
  KeepLane(
    const std::string & name, const BT::NodeConfig & config, std::shared_ptr<BehaviorContext> ctx,
    rclcpp::Logger logger, rclcpp::Clock::SharedPtr clock);

  /// @return Always SUCCESS.
  BT::NodeStatus tick() override;
};

/**
 * @brief Longitudinal constraint: stop for a red light, or a yellow light that can be stopped for.
 *
 * Uses the stable (hysteresis-filtered) red/yellow state. A yellow light only adds a stop
 * when the ego can stop before the line at yellow_stop_decel; otherwise it proceeds.
 */
class ApplyTrafficLightConstraint : public ActionBase
{
public:
  ApplyTrafficLightConstraint(
    const std::string & name, const BT::NodeConfig & config, std::shared_ptr<BehaviorContext> ctx,
    rclcpp::Logger logger, rclcpp::Clock::SharedPtr clock);

  /// @return Always SUCCESS, with or without a stop added.
  BT::NodeStatus tick() override;
};

/**
 * @brief Longitudinal constraint: time-gap following behind the lead vehicle.
 *
 * Adds a stop at standstill_gap behind the leader and, inside the desired time gap,
 * caps speed at the leader's speed. Skipped while the avoidance maneuver is passing
 * that same obstacle.
 */
class ApplyLeadVehicleConstraint : public ActionBase
{
public:
  ApplyLeadVehicleConstraint(
    const std::string & name, const BT::NodeConfig & config, std::shared_ptr<BehaviorContext> ctx,
    rclcpp::Logger logger, rclcpp::Clock::SharedPtr clock);

  /// @return Always SUCCESS, with or without constraints added.
  BT::NodeStatus tick() override;
};

}  // namespace behavior_planner

#endif  // BEHAVIOR_PLANNER__ACTIONS_HPP_
