#ifndef PB_NAV2_PLUGINS__BEHAVIORS__TUNNEL_PROGRESS_CHECKER_HPP_
#define PB_NAV2_PLUGINS__BEHAVIORS__TUNNEL_PROGRESS_CHECKER_HPP_

#include <atomic>
#include <chrono>

#include "nav2_controller/plugins/simple_progress_checker.hpp"
#include "std_msgs/msg/bool.hpp"

namespace pb_nav2_plugins
{
class TunnelProgressChecker : public nav2_controller::SimpleProgressChecker
{
public:
  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    const std::string & plugin_name) override;

  bool check(geometry_msgs::msg::PoseStamped & current_pose) override;

private:
  using Clock = std::chrono::steady_clock;
  std::atomic<Clock::time_point> hold_until_{Clock::time_point::min()};
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr hold_sub_;
};
}  // namespace pb_nav2_plugins

#endif
