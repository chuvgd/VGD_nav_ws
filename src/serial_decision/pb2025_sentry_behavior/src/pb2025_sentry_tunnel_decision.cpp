#include "pb2025_sentry_behavior/pb2025_sentry_tunnel_decision.hpp"

#include <cmath>

#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

using namespace std::chrono_literals;

namespace pb2025_sentry_behavior
{

SentryTunnelDecision::SentryTunnelDecision(const rclcpp::NodeOptions & options)
: Node("pb2025_sentry_tunnel_decision", options)
{
  // 构造函数初始化变量和处理回调
  tunnel_enabled_ = declare_parameter("tunnel_enabled", false);
  input_cmd_vel_topic_ = declare_parameter<std::string>("input_cmd_vel_topic", "cmd_vel");
  output_cmd_vel_topic_ = declare_parameter<std::string>("output_cmd_vel_topic", "cmd_vel_tunnel");
  tunnel_command_topic_ = declare_parameter<std::string>("tunnel_command_topic", "tunnel/command");
  tunnel_fold_status_topic_ = declare_parameter<std::string>(
    "tunnel_fold_status_topic", "tunnel/fold_status");
  tunnel_holding_topic_ = declare_parameter<std::string>("tunnel_holding_topic", "tunnel/holding");

  output_cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>(output_cmd_vel_topic_, 10);
  input_cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
    input_cmd_vel_topic_, 10,
    std::bind(&SentryTunnelDecision::cmdVelCallback, this, std::placeholders::_1));
  timer_ = create_wall_timer(20ms, std::bind(&SentryTunnelDecision::timerCallback, this));

  if (!tunnel_enabled_) {
    return;
  }

  const auto ramp_ms = declare_parameter("tunnel_ramp_ms", 200);
  const auto stop_dwell_ms = declare_parameter("tunnel_stop_dwell_ms", 200);
  const auto exit_dwell_ms = declare_parameter("tunnel_exit_dwell_ms", 200);
  tunnel_odom_topic_ = declare_parameter<std::string>("tunnel_odom_topic", "odometry");
  tunnel_path_topic_ = declare_parameter<std::string>("tunnel_path_topic", "local_plan");
  tunnel_robot_frame_ = declare_parameter<std::string>("semantic_robot_frame", "chassis");
  const auto semantic_map_file = declare_parameter<std::string>("semantic_map_file", "");
  const auto tunnel_regions = declare_parameter<std::vector<std::string>>(
    "tunnel_regions", {"hole1", "hole2", "hole3", "hole4"});
  tunnel_stop_linear_speed_ = declare_parameter("tunnel_stop_linear_speed", 0.03);
  tunnel_exit_margin_ = declare_parameter("tunnel_exit_margin", 0.65);
  tunnel_guard_margin_ = declare_parameter("tunnel_guard_margin", 0.60);
  tunnel_lookahead_ = declare_parameter("tunnel_lookahead", 1.80);

  // 防御性编程
  if (ramp_ms <= 0 || stop_dwell_ms <= 0 || exit_dwell_ms <= 0 ||
    tunnel_odom_topic_.empty() || tunnel_path_topic_.empty() || tunnel_robot_frame_.empty() ||
    tunnel_command_topic_.empty() || tunnel_fold_status_topic_.empty() ||
    tunnel_holding_topic_.empty() || !std::isfinite(tunnel_stop_linear_speed_) ||
    tunnel_stop_linear_speed_ <= 0.0 || !std::isfinite(tunnel_exit_margin_) ||
    !std::isfinite(tunnel_guard_margin_) || !std::isfinite(tunnel_lookahead_) ||
    tunnel_guard_margin_ <= 0.0 || tunnel_exit_margin_ < tunnel_guard_margin_ ||
    tunnel_lookahead_ < tunnel_exit_margin_)
  {
    RCLCPP_ERROR(get_logger(), "Invalid tunnel decision configuration; motion remains stopped");
    return;
  }

  std::string error;
  if (!tunnel_regions_.load(semantic_map_file, tunnel_regions, error)) {
    RCLCPP_ERROR(get_logger(), "Could not load tunnel regions: %s", error.c_str());
    return;
  }

  tunnel_ramp_ = std::chrono::milliseconds(ramp_ms);
  tunnel_stop_dwell_ = std::chrono::milliseconds(stop_dwell_ms);
  tunnel_exit_dwell_ = std::chrono::milliseconds(exit_dwell_ms);
  tunnel_ready_ = true;

  // 发布折叠命令话题
  tunnel_command_pub_ = create_publisher<pb_rm_interfaces::msg::TunnelCommand>(
    tunnel_command_topic_, 10);
  // 发布隧道区域话题
  tunnel_zone_pub_ = create_publisher<pb_rm_interfaces::msg::TunnelZone>("tunnel/zone", 10);
  // 发布hold话题和nav2自定义插件进行联动
  tunnel_holding_pub_ = create_publisher<std_msgs::msg::Bool>(tunnel_holding_topic_, 10);
  // 订阅里程计话题检测速度是否是减速到规定小速度
  odometry_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    tunnel_odom_topic_, rclcpp::SensorDataQoS().keep_last(1),
    std::bind(&SentryTunnelDecision::odometryCallback, this, std::placeholders::_1));
  // 订阅局部路径规划的路径话题
  path_sub_ = create_subscription<nav_msgs::msg::Path>(
    tunnel_path_topic_, rclcpp::SensorDataQoS().keep_last(1),
    std::bind(&SentryTunnelDecision::pathCallback, this, std::placeholders::_1));
  // 订阅下位机折叠状态话题
  fold_status_sub_ = create_subscription<pb_rm_interfaces::msg::TunnelFoldStatus>(
    tunnel_fold_status_topic_, 10,
    std::bind(&SentryTunnelDecision::foldStatusCallback, this, std::placeholders::_1));
  tunnel_tf_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tunnel_tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tunnel_tf_);
}

void SentryTunnelDecision::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  // 订阅坐标变换后的速度并进行相关的成员变量的更新
  std::lock_guard<std::mutex> lock(mutex_);
  latest_cmd_vel_ = *msg;
  cmd_vel_at_ = TunnelInterlock::Clock::now();
}

void SentryTunnelDecision::pathCallback(const nav_msgs::msg::Path::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  latest_path_ = msg;
}

void SentryTunnelDecision::odometryCallback(const nav_msgs::msg::Odometry & msg)
{
  const rclcpp::Time stamp(msg.header.stamp);
  const auto age = (now() - stamp).seconds();
  const auto & twist = msg.twist.twist;
  const auto & covariance = msg.twist.covariance;
  const double linear = std::hypot(twist.linear.x, twist.linear.y);
  const auto known = [](double value) {
      return std::isfinite(value) && value >= 0.0 && value < 1e6;
    };
  const bool valid = stamp.nanoseconds() > 0 && age >= -0.05 && age <= 0.15 &&
    std::isfinite(linear) && known(covariance[0]) && known(covariance[7]);

  std::lock_guard<std::mutex> lock(mutex_);
  if (!valid || stamp.nanoseconds() < odom_stamp_) {
    odom_at_ = TunnelInterlock::TimePoint::min();
    odom_stamp_ = 0;
    stopped_ = false;
  } else if (stamp.nanoseconds() != odom_stamp_) {
    odom_stamp_ = stamp.nanoseconds();
    odom_at_ = TunnelInterlock::Clock::now();
    stopped_ = linear <= tunnel_stop_linear_speed_;
  }
  tunnel_interlock_.observeMotion(stopped_);
}

void SentryTunnelDecision::foldStatusCallback(
  const pb_rm_interfaces::msg::TunnelFoldStatus & msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  tunnel_interlock_.receiveFeedback(msg.request_id, msg.folded);
}

std::optional<bool> SentryTunnelDecision::tunnelPathIntersects(
  SemanticRegions::Point origin, const rclcpp::Time & now_time,
  const nav_msgs::msg::Path::ConstSharedPtr & path)
{
  // 防御性编程
  if (!path || path->poses.empty() || path->header.frame_id.empty()) {
    return std::nullopt;
  }
  const rclcpp::Time stamp(path->header.stamp);
  const auto age = (now_time - stamp).seconds();
  if (stamp.nanoseconds() == 0 || age < 0.0 || age > 0.25) {
    return std::nullopt;
  }

  try {
    tf2::Transform to_map;
    to_map.setIdentity();
    if (path->header.frame_id != "map") {
      const auto transform = tunnel_tf_->lookupTransform(
        "map", path->header.frame_id, stamp);
      tf2::fromMsg(transform.transform, to_map);
    }
    std::vector<SemanticRegions::Point> transformed_path;
    transformed_path.reserve(path->poses.size());
    for (const auto & pose : path->poses) {
      if (!pose.header.frame_id.empty() && pose.header.frame_id != path->header.frame_id) {
        return std::nullopt;
      }
      const auto & position = pose.pose.position;
      const auto point = to_map * tf2::Vector3(position.x, position.y, position.z);
      if (!std::isfinite(point.x()) || !std::isfinite(point.y())) {
        return std::nullopt;
      }
      transformed_path.emplace_back(point.x(), point.y());
    }
    return tunnel_regions_.intersectsPath(origin, transformed_path, tunnel_lookahead_);
  } catch (const tf2::TransformException &) {
    return std::nullopt;
  }
}

std::optional<TunnelInterlock::Zone> SentryTunnelDecision::updateTunnelRegion(
  const rclcpp::Time & now_time, const nav_msgs::msg::Path::ConstSharedPtr & path)
{
  try {
    // map 2 chassis坐标变换(以map为基坐标系)
    const auto pose = tunnel_tf_->lookupTransform("map", tunnel_robot_frame_, tf2::TimePointZero);
    const auto age = now_time - rclcpp::Time(pose.header.stamp);
    const auto & position = pose.transform.translation;
    // 防御性编程
    if (age.seconds() < -0.10 || age.seconds() > 0.25 ||
      !std::isfinite(position.x) || !std::isfinite(position.y))
    {
      tunnel_approach_.interruptClearance();
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Tunnel TF map <- %s is stale or invalid (age %.3f s)",
        tunnel_robot_frame_.c_str(), age.seconds());
      return std::nullopt;
    }

    const bool guarded = tunnel_regions_.contains(
      position.x, position.y, 0.0, tunnel_guard_margin_);
    const bool within_lookahead = tunnel_regions_.contains(
      position.x, position.y, 0.0, tunnel_lookahead_);
    const auto intersection = within_lookahead ?
      tunnelPathIntersects({position.x, position.y}, now_time, path) : std::optional<bool>(false);
    if (!guarded && !intersection.has_value()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Near a tunnel with no usable local path; treating it as an approach");
    }
    const bool approach = guarded || intersection.value_or(true);
    const bool clear = !tunnel_regions_.contains(
      position.x, position.y, 0.0, tunnel_exit_margin_);
    const bool active = tunnel_approach_.update(
      approach, clear, TunnelApproach::Clock::now(), tunnel_exit_dwell_);
    return guarded ? TunnelInterlock::Zone::Guard :
      active ? TunnelInterlock::Zone::Approach : TunnelInterlock::Zone::Clear;
  } catch (const tf2::TransformException & ex) {
    tunnel_approach_.interruptClearance();
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "Tunnel TF unavailable: %s", ex.what());
    return std::nullopt;
  }
}

void SentryTunnelDecision::publishPassThrough(
  const geometry_msgs::msg::Twist & input, bool fresh)
{
  geometry_msgs::msg::Twist output = input;
  if (!fresh) {
    output = geometry_msgs::msg::Twist{};
  } else if (!std::isfinite(output.linear.x) || !std::isfinite(output.linear.y)) {
    output.linear.x = 0.0;
    output.linear.y = 0.0;
  }
  output_cmd_vel_pub_->publish(output);
}

void SentryTunnelDecision::timerCallback()
{
  geometry_msgs::msg::Twist input;
  bool cmd_fresh = false;
  nav_msgs::msg::Path::ConstSharedPtr path;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    input = latest_cmd_vel_;
    path = latest_path_;
    cmd_fresh = cmd_vel_at_ != TunnelInterlock::TimePoint::min() &&
      TunnelInterlock::Clock::now() - cmd_vel_at_ <= 500ms;
  }

  if (!tunnel_enabled_) {
    publishPassThrough(input, cmd_fresh);
    return;
  }
  if (!tunnel_ready_) {
    publishPassThrough(geometry_msgs::msg::Twist{}, false);
    return;
  }

  const auto now_steady = TunnelInterlock::Clock::now();
  const auto now_ros = now();
  // 区域状态机，统一map坐标系
  const auto zone = updateTunnelRegion(now_ros, path);
  TunnelInterlock::Command command;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (zone.has_value()) {
      tunnel_interlock_.receiveRegion(*zone, now_steady);
    }
    command = tunnel_interlock_.tick(
      now_steady, tunnel_ramp_, odom_at_, stopped_, tunnel_stop_dwell_);
  }

  if (!cmd_fresh) {
    input = geometry_msgs::msg::Twist{};
  } else if (command.velocity_scale == 0.0f ||
    !std::isfinite(input.linear.x) || !std::isfinite(input.linear.y))
  {
    input.linear.x = 0.0;
    input.linear.y = 0.0;
  } else {
    input.linear.x *= command.velocity_scale;
    input.linear.y *= command.velocity_scale;
  }

  pb_rm_interfaces::msg::TunnelCommand command_msg;
  command_msg.request_id = command.request_id;
  command_msg.fold_gimbal = command.fold_gimbal;
  command_msg.holding = command.velocity_scale < 1.0f;
  tunnel_command_pub_->publish(command_msg);

  std_msgs::msg::Bool holding_msg;
  holding_msg.data = command_msg.holding;
  tunnel_holding_pub_->publish(holding_msg);

  if (zone.has_value()) {
    pb_rm_interfaces::msg::TunnelZone zone_msg;
    zone_msg.zone = *zone == TunnelInterlock::Zone::Clear ? zone_msg.CLEAR :
      *zone == TunnelInterlock::Zone::Approach ? zone_msg.APPROACH : zone_msg.GUARD;
    tunnel_zone_pub_->publish(zone_msg);
  }
  output_cmd_vel_pub_->publish(input);
}

}  // namespace pb2025_sentry_behavior

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<pb2025_sentry_behavior::SentryTunnelDecision>(
    rclcpp::NodeOptions{});
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
