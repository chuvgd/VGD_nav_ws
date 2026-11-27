#ifndef PB2025_SENTRY_BEHAVIOR__PB2025_SENTRY_TUNNEL_DECISION_HPP_
#define PB2025_SENTRY_BEHAVIOR__PB2025_SENTRY_TUNNEL_DECISION_HPP_

#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pb_rm_interfaces/msg/tunnel_command.hpp"
#include "pb_rm_interfaces/msg/tunnel_fold_status.hpp"
#include "pb_rm_interfaces/msg/tunnel_zone.hpp"
#include "pb2025_sentry_behavior/tools/semantic_regions.hpp"
#include "pb2025_sentry_behavior/tools/tunnel_approach.hpp"
#include "pb2025_sentry_behavior/tools/tunnel_interlock.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace pb2025_sentry_behavior
{

class SentryTunnelDecision : public rclcpp::Node
{
public:
  explicit SentryTunnelDecision(const rclcpp::NodeOptions & options);

private:
  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
  void odometryCallback(const nav_msgs::msg::Odometry & msg);
  void foldStatusCallback(const pb_rm_interfaces::msg::TunnelFoldStatus & msg);
  void pathCallback(const nav_msgs::msg::Path::ConstSharedPtr msg);
  void timerCallback();

  std::optional<bool> tunnelPathIntersects(
    SemanticRegions::Point origin, const rclcpp::Time & now,
    const nav_msgs::msg::Path::ConstSharedPtr & path);
  std::optional<TunnelInterlock::Zone> updateTunnelRegion(
    const rclcpp::Time & now, const nav_msgs::msg::Path::ConstSharedPtr & path);
  void publishPassThrough(const geometry_msgs::msg::Twist & input, bool fresh);

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr output_cmd_vel_pub_;
  rclcpp::Publisher<pb_rm_interfaces::msg::TunnelCommand>::SharedPtr tunnel_command_pub_;
  rclcpp::Publisher<pb_rm_interfaces::msg::TunnelZone>::SharedPtr tunnel_zone_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr tunnel_holding_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr input_cmd_vel_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<pb_rm_interfaces::msg::TunnelFoldStatus>::SharedPtr fold_status_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::mutex mutex_;
  geometry_msgs::msg::Twist latest_cmd_vel_;
  TunnelInterlock::TimePoint cmd_vel_at_ = TunnelInterlock::TimePoint::min();
  nav_msgs::msg::Path::ConstSharedPtr latest_path_;
  TunnelInterlock::TimePoint odom_at_ = TunnelInterlock::TimePoint::min();
  int64_t odom_stamp_ = 0;
  bool stopped_ = false;

  bool tunnel_enabled_ = false;
  bool tunnel_ready_ = false;
  std::string input_cmd_vel_topic_;
  std::string output_cmd_vel_topic_;
  std::string tunnel_command_topic_;
  std::string tunnel_fold_status_topic_;
  std::string tunnel_holding_topic_;
  std::string tunnel_path_topic_;
  std::string tunnel_odom_topic_;
  std::string tunnel_robot_frame_;
  double tunnel_stop_linear_speed_ = 0.03;
  double tunnel_exit_margin_ = 0.65;
  double tunnel_guard_margin_ = 0.60;
  double tunnel_lookahead_ = 1.80;
  std::chrono::milliseconds tunnel_ramp_{200};
  std::chrono::milliseconds tunnel_stop_dwell_{200};
  std::chrono::milliseconds tunnel_exit_dwell_{200};

  SemanticRegions tunnel_regions_;
  TunnelApproach tunnel_approach_;
  TunnelInterlock tunnel_interlock_{static_cast<uint32_t>(
    std::chrono::duration_cast<std::chrono::milliseconds>(
      TunnelInterlock::Clock::now().time_since_epoch()).count())};
  std::unique_ptr<tf2_ros::Buffer> tunnel_tf_;
  std::unique_ptr<tf2_ros::TransformListener> tunnel_tf_listener_;
};

}  // namespace pb2025_sentry_behavior

#endif  // PB2025_SENTRY_BEHAVIOR__PB2025_SENTRY_TUNNEL_DECISION_HPP_
