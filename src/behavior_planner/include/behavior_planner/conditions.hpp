// Copyright 2026 Abdelrahman Eldesouky
// SPDX-License-Identifier: MIT

#ifndef BEHAVIOR_PLANNER__CONDITIONS_HPP_
#define BEHAVIOR_PLANNER__CONDITIONS_HPP_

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
 * @brief Base class for synchronous behavior tree condition nodes.
 *
 * This class stores the shared behavior context, ROS logger, and ROS clock used
 * by all behavior planner condition nodes. Concrete conditions read from the
 * shared context and return SUCCESS or FAILURE based on the current driving
 * situation.
 */
class ConditionBase : public BT::ConditionNode
{
public:
  /**
   * @brief Construct a behavior tree condition node.
   *
   * @param name BehaviorTree.CPP node name.
   * @param config BehaviorTree.CPP node configuration.
   * @param ctx Shared behavior context containing route, perception, and
   * traffic state.
   * @param logger ROS 2 logger used by the condition node.
   * @param clock ROS 2 clock used for throttled logging and timing logic.
   */
  ConditionBase(
    const std::string & name, const BT::NodeConfig & config, std::shared_ptr<BehaviorContext> ctx,
    rclcpp::Logger logger, rclcpp::Clock::SharedPtr clock)
  : BT::ConditionNode(name, config),
    ctx_(std::move(ctx)),
    view_(*ctx_),
    logger_(logger),
    clock_(std::move(clock))
  {
  }

  /**
   * @brief Return the BehaviorTree.CPP ports exposed by this node.
   *
   * The current condition nodes read directly from the shared behavior context
   * and do not require explicit input/output ports.
   *
   * @return Empty port list.
   */
  static BT::PortsList providedPorts() {return {};}

protected:
  std::shared_ptr<BehaviorContext> ctx_;  ///< Kept alive; use view_ in tick() implementations.
  ConditionView view_;  ///< Narrow interface: read ctx, write only avoidance state.
  rclcpp::Logger logger_;
  rclcpp::Clock::SharedPtr clock_;
};

/**
 * @brief Condition node that checks whether a leading vehicle or obstacle is
 * detected.
 *
 * The detected object can later be classified as moving or static by other
 * condition nodes.
 */
class IsLeadingVehicleDetected : public ConditionBase
{
public:
  /**
   * @brief Construct the IsLeadingVehicleDetected condition node.
   *
   * @param name BehaviorTree.CPP node name.
   * @param config BehaviorTree.CPP node configuration.
   * @param ctx Shared behavior context.
   * @param logger ROS 2 logger.
   * @param clock ROS 2 clock.
   */
  IsLeadingVehicleDetected(
    const std::string & name, const BT::NodeConfig & config, std::shared_ptr<BehaviorContext> ctx,
    rclcpp::Logger logger, rclcpp::Clock::SharedPtr clock);

  /**
   * @brief Evaluate whether a leading object exists in front of the ego
   * vehicle.
   *
   * @return BT::NodeStatus::SUCCESS if a leading object is detected, otherwise
   * BT::NodeStatus::FAILURE.
   */
  BT::NodeStatus tick() override;
};

/**
 * @brief Condition node that checks whether the detected leading object is
 * static.
 *
 * A static leading object can trigger either avoidance or waiting behavior.
 */
class IsLeadingVehicleStatic : public ConditionBase
{
public:
  /**
   * @brief Construct the IsLeadingVehicleStatic condition node.
   *
   * @param name BehaviorTree.CPP node name.
   * @param config BehaviorTree.CPP node configuration.
   * @param ctx Shared behavior context.
   * @param logger ROS 2 logger.
   * @param clock ROS 2 clock.
   */
  IsLeadingVehicleStatic(
    const std::string & name, const BT::NodeConfig & config, std::shared_ptr<BehaviorContext> ctx,
    rclcpp::Logger logger, rclcpp::Clock::SharedPtr clock);

  /**
   * @brief Evaluate whether the detected leading object is static.
   *
   * @return BT::NodeStatus::SUCCESS if the leading object is static, otherwise
   * BT::NodeStatus::FAILURE.
   */
  BT::NodeStatus tick() override;
};

/**
 * @brief Condition: the ego is far enough from a traffic light (junction) to start avoiding.
 *
 * Overtaking near a junction, or past a car queued at a red light, is not allowed.
 * Returns SUCCESS while an avoidance maneuver is already latched so it is not
 * aborted half way; otherwise FAILURE when a relevant traffic light is closer than
 * avoidance_junction_clearance.
 */
class IsClearOfJunction : public ConditionBase
{
public:
  IsClearOfJunction(
    const std::string & name, const BT::NodeConfig & config, std::shared_ptr<BehaviorContext> ctx,
    rclcpp::Logger logger, rclcpp::Clock::SharedPtr clock);

  BT::NodeStatus tick() override;
};

/**
 * @brief Condition node that checks whether obstacle avoidance is currently
 * allowed.
 *
 * This condition represents a high-level feasibility gate for avoidance. The
 * actual trajectory generation is handled by the local planner.
 */
class IsAvoidancePossible : public ConditionBase
{
public:
  /**
   * @brief Construct the IsAvoidancePossible condition node.
   *
   * @param name BehaviorTree.CPP node name.
   * @param config BehaviorTree.CPP node configuration.
   * @param ctx Shared behavior context.
   * @param logger ROS 2 logger.
   * @param clock ROS 2 clock.
   */
  IsAvoidancePossible(
    const std::string & name, const BT::NodeConfig & config, std::shared_ptr<BehaviorContext> ctx,
    rclcpp::Logger logger, rclcpp::Clock::SharedPtr clock);

  /**
   * @brief Evaluate whether an avoidance maneuver may be requested.
   *
   * @return BT::NodeStatus::SUCCESS if avoidance is allowed, otherwise
   * BT::NodeStatus::FAILURE.
   */
  BT::NodeStatus tick() override;
};

}  // namespace behavior_planner

#endif  // BEHAVIOR_PLANNER__CONDITIONS_HPP_
