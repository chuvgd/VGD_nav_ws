#include "pb2025_sentry_behavior/plugins/condition/is_enemy_in_range.hpp"

#include <cmath>

namespace pb2025_sentry_behavior
{

IsEnemyInRangeCondition::IsEnemyInRangeCondition(
  const std::string & name, const BT::NodeConfig & config)
: BT::SimpleConditionNode(
    name, std::bind(&IsEnemyInRangeCondition::checkEnemyInRange, this), config)
{
}

BT::NodeStatus IsEnemyInRangeCondition::checkEnemyInRange()
{
  auto msg = getInput<std_msgs::msg::String>("key_port");
  if (!msg) {
    RCLCPP_ERROR(logger_, "Vision string message is not available");
    return BT::NodeStatus::FAILURE;
  }

  double x, y;
  bool detected;
  if (!parseVisionString(msg->data, x, y, detected)) {
    RCLCPP_WARN_THROTTLE(
      logger_, clock_, 2000, "Invalid vision data, expected x,y,flag,id: '%s'", msg->data.c_str());
    return BT::NodeStatus::FAILURE;
  }
  if (!detected) {
    return BT::NodeStatus::FAILURE;
  }

  // 解析距离
  double max_distance;
  if (!getInput<double>("max_distance", max_distance)) {
    RCLCPP_ERROR(logger_, "Missing required input [max_distance]");
    return BT::NodeStatus::FAILURE;
  }

  const double distance = std::hypot(x, y);

  if (distance <= max_distance) {
    RCLCPP_INFO(
      logger_, "Enemy in range: dist=%.2f <= max=%.2f (x=%.2f, y=%.2f)", distance, max_distance, x,
      y);
    return BT::NodeStatus::SUCCESS;
  }

  RCLCPP_DEBUG(logger_, "Enemy out of range: dist=%.2f > max=%.2f", distance, max_distance);
  return BT::NodeStatus::FAILURE;
}

BT::PortsList IsEnemyInRangeCondition::providedPorts()
{
  return {
    BT::InputPort<std_msgs::msg::String>(
      "key_port", "{@vision_string_data}", "Vision string data port on blackboard"),
    BT::InputPort<double>("max_distance", 5.0, "Maximum engagement distance (meters)"),
  };
}

}  // namespace pb2025_sentry_behavior

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<pb2025_sentry_behavior::IsEnemyInRangeCondition>("IsEnemyInRange");
}
