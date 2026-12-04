#include "pb_nav2_plugins/behaviors/tunnel_progress_checker.hpp"

namespace pb_nav2_plugins
{
void TunnelProgressChecker::initialize(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, const std::string & plugin_name)
{
  SimpleProgressChecker::initialize(parent, plugin_name);
  auto node = parent.lock();
  hold_sub_ = node->create_subscription<std_msgs::msg::Bool>(
    "tunnel/holding", 1, [this](const std_msgs::msg::Bool & msg) {
      hold_until_ =
        msg.data ? Clock::now() + std::chrono::milliseconds(300) : Clock::time_point::min();
    });
}

bool TunnelProgressChecker::check(geometry_msgs::msg::PoseStamped & current_pose)
{
  if (Clock::now() < hold_until_.load()) {
    reset();
    return true;
  }
  return SimpleProgressChecker::check(current_pose);
}
}  // namespace pb_nav2_plugins

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(pb_nav2_plugins::TunnelProgressChecker, nav2_core::ProgressChecker)
