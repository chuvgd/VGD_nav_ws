#include <atomic>
#include <chrono>

#include "nav2_controller/plugins/simple_progress_checker.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "std_msgs/msg/bool.hpp"

namespace pb_nav2_plugins
{
class TunnelProgressChecker : public nav2_controller::SimpleProgressChecker
{
public:
  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    const std::string & plugin_name) override
  {
    SimpleProgressChecker::initialize(parent, plugin_name);
    auto node = parent.lock();
    hold_sub_ = node->create_subscription<std_msgs::msg::Bool>(
      "tunnel/holding", 1, [this](const std_msgs::msg::Bool & msg) {
        hold_until_ = msg.data ? Clock::now() + std::chrono::milliseconds(300) :
          Clock::time_point::min();
      });
  }

  bool check(geometry_msgs::msg::PoseStamped & current_pose) override
  {
    if (Clock::now() < hold_until_.load()) {
      reset();
      return true;
    }
    return SimpleProgressChecker::check(current_pose);
  }

private:
  using Clock = std::chrono::steady_clock;
  std::atomic<Clock::time_point> hold_until_{Clock::time_point::min()};
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr hold_sub_;
};
}  // namespace pb_nav2_plugins

PLUGINLIB_EXPORT_CLASS(pb_nav2_plugins::TunnelProgressChecker, nav2_core::ProgressChecker)
