#include "rog_terrain_perception/rog_terrain_perception_node.hpp"

#include "rog_terrain_perception/core/ground_estimator.hpp"
#include "rog_terrain_perception/core/ray_visibility.hpp"
#include "rog_terrain_perception/pipeline/terrain_pipeline.hpp"
#include "rog_terrain_perception/ros/parameter_loader.hpp"
#include "rog_terrain_perception/semantics/column_classifier.hpp"
#include "rog_terrain_perception/semantics/column_features.hpp"
#include "rog_terrain_perception/semantics/slope_drop.hpp"
#include "rog_terrain_perception/semantics/temporal_filter.hpp"
#include "rog_terrain_perception/semantics/terrain_projection.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>

#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/LinearMath/Transform.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace rog_terrain_perception {

namespace {
inline int wrapCoord(int v, int n) {
  int r = v % n;
  return r < 0 ? r + n : r;
}

void fillXYZCloud(const std::vector<Eigen::Vector3d> &pts_odom,
                  const std::string &frame_id, const rclcpp::Time &stamp,
                  sensor_msgs::msg::PointCloud2 &out) {
  out.header.frame_id = frame_id;
  out.header.stamp = stamp;
  out.height = 1;
  out.width = static_cast<uint32_t>(pts_odom.size());
  out.is_dense = true;
  sensor_msgs::PointCloud2Modifier mod(out);
  mod.setPointCloud2FieldsByString(1, "xyz");
  mod.resize(pts_odom.size());
  sensor_msgs::PointCloud2Iterator<float> ox(out, "x"), oy(out, "y"),
      oz(out, "z");
  for (const auto &gp : pts_odom) {
    *ox = static_cast<float>(gp.x());
    *oy = static_cast<float>(gp.y());
    *oz = static_cast<float>(gp.z());
    ++ox;
    ++oy;
    ++oz;
  }
}

} // namespace

RogTerrainPerceptionNode::RogTerrainPerceptionNode(
    const rclcpp::NodeOptions &options)
    : Node("rog_terrain_perception", options) {
  config_ = loadTerrainConfig(*this);
  pipeline_.initialize(config_);

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  terrain_grid_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      "rog_terrain/terrain_grid", rclcpp::QoS(1).reliable());
  ground_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "rog_terrain/ground_points", rclcpp::SensorDataQoS());
  obstacle_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "rog_terrain/obstacle_points", rclcpp::SensorDataQoS());
  overhead_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "rog_terrain/overhead_points", rclcpp::SensorDataQoS());
  layer_type_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "rog_terrain/layer_type", rclcpp::QoS(5).reliable());

  cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      config_.cloud_topic, rclcpp::SensorDataQoS(),
      std::bind(&RogTerrainPerceptionNode::cloudCallback, this,
                std::placeholders::_1));

  RCLCPP_INFO(get_logger(),
              "RogTerrainPerceptionNode V2 (event-driven) started: cloud=%s "
              "odom=%s grid=%dx%dx%d (res=%.2fm, z_margin=%.2fm, "
              "semantic=%.1fHz, publish=%.1fHz)",
              config_.cloud_topic.c_str(), config_.odom_frame.c_str(),
              pipeline_.width(), pipeline_.height(), pipeline_.depth(),
              pipeline_.resolution(), config_.z_lower_margin,
              config_.semantic_rate, config_.publish_rate);
  if (config_.publish_rate > config_.semantic_rate + 1e-6) {
    RCLCPP_INFO(
        get_logger(),
        "publish_rate (%.1f Hz) is above semantic_rate (%.1f Hz); publishing "
        "is limited by semantic updates",
        config_.publish_rate, config_.semantic_rate);
  }
}

void RogTerrainPerceptionNode::cloudCallback(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
  if (!msg || msg->data.empty() || msg->point_step == 0) {
    return;
  }

  // Strict TF lookup: do NOT fall back to TimePointZero or (0,0,0)
  tf2::Transform cloud_to_odom;
  cloud_to_odom.setIdentity();
  if (msg->header.frame_id != config_.odom_frame) {
    try {
      auto tf_msg = tf_buffer_->lookupTransform(
          config_.odom_frame, msg->header.frame_id, msg->header.stamp,
          tf2::durationFromSec(config_.tf_timeout));
      tf2::fromMsg(tf_msg.transform, cloud_to_odom);
    } catch (const tf2::TransformException &ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Dropping cloud: failed TF %s -> %s: %s",
                           config_.odom_frame.c_str(),
                           msg->header.frame_id.c_str(), ex.what());
      return;
    }
  }

  double r_x = 0.0, r_y = 0.0, r_z = 0.0;
  try {
    auto tf_rob = tf_buffer_->lookupTransform(
        config_.odom_frame, config_.robot_frame, msg->header.stamp,
        tf2::durationFromSec(config_.tf_timeout));
    r_x = tf_rob.transform.translation.x;
    r_y = tf_rob.transform.translation.y;
    r_z = tf_rob.transform.translation.z;
  } catch (const tf2::TransformException &ex) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                         "Dropping cloud: failed TF %s -> %s: %s",
                         config_.odom_frame.c_str(),
                         config_.robot_frame.c_str(), ex.what());
    return;
  }

  double sx = r_x, sy = r_y, sz = r_z + 0.21;
  bool have_sensor_origin = false;
  try {
    auto tf_sens = tf_buffer_->lookupTransform(
        config_.odom_frame, config_.sensor_frame, msg->header.stamp,
        tf2::durationFromSec(config_.tf_timeout));
    sx = tf_sens.transform.translation.x;
    sy = tf_sens.transform.translation.y;
    sz = tf_sens.transform.translation.z;
    have_sensor_origin = true;
  } catch (const tf2::TransformException &) {
    have_sensor_origin = false;
  }

  const rclcpp::Time cloud_stamp(msg->header.stamp);
  const double stamp_sec = (cloud_stamp.nanoseconds() > 0)
                               ? cloud_stamp.seconds()
                               : this->get_clock()->now().seconds();
  const rclcpp::Time effective_stamp =
      (cloud_stamp.nanoseconds() > 0) ? cloud_stamp : this->get_clock()->now();

  std::vector<Eigen::Vector3d> points;
  points.reserve(static_cast<size_t>(msg->width) *
                 static_cast<size_t>(msg->height));
  const bool need_transform = (msg->header.frame_id != config_.odom_frame);
  sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
  sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
  sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");
  for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
    const double fx = *iter_x;
    const double fy = *iter_y;
    const double fz = *iter_z;
    if (!std::isfinite(fx) || !std::isfinite(fy) || !std::isfinite(fz)) {
      continue;
    }
    Eigen::Vector3d p(fx, fy, fz);
    if (need_transform) {
      const tf2::Vector3 tp = cloud_to_odom(tf2::Vector3(fx, fy, fz));
      p = Eigen::Vector3d(tp.x(), tp.y(), tp.z());
    }
    points.push_back(p);
  }

  pipeline::TerrainPipelineInput input;
  input.points_odom = std::move(points);
  input.have_sensor_origin = have_sensor_origin;
  input.sx = sx;
  input.sy = sy;
  input.sz = sz;
  input.rx = r_x;
  input.ry = r_y;
  input.rz = r_z;
  input.stamp_sec = stamp_sec;
  input.pub_debug = (layer_type_pub_->get_subscription_count() > 0);
  input.pub_ground = (ground_pub_->get_subscription_count() > 0);
  input.pub_overhead = (overhead_pub_->get_subscription_count() > 0);

  pipeline::TerrainPipelineOutput out;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    pipeline_.processCloud(input, out);
  }

  // A semantic update replaces the retained snapshot.  Map/raycast updates
  // that did not produce semantics do not touch the snapshot.
  if (out.valid) {
    latest_semantic_output_ = std::move(out);
    latest_semantic_stamp_ = effective_stamp;
    has_semantic_snapshot_ = true;
    semantic_pending_publish_ = true;
  }

  // Publishing only consumes a snapshot already produced by semantics.  It
  // may publish that snapshot after a later cloud arrives, but never before
  // the first semantic update and never twice without a new semantic frame.
  if (!has_semantic_snapshot_ || !semantic_pending_publish_) {
    return;
  }
  const double min_pub_dt = 1.0 / std::max(1.0, config_.publish_rate);
  if (!has_published_ || stamp_sec < last_publish_sec_ ||
      (stamp_sec - last_publish_sec_) >= min_pub_dt - 1e-3) {
    publishOutput(latest_semantic_stamp_, latest_semantic_output_);
    has_published_ = true;
    last_publish_sec_ = stamp_sec;
    semantic_pending_publish_ = false;
  }
}

void RogTerrainPerceptionNode::publishOutput(
    const rclcpp::Time &stamp, const pipeline::TerrainPipelineOutput &out) {
  const double resolution_ = out.resolution;
  const int nx_ = out.width;
  const int ny_ = out.height;
  const double grid_origin_x = out.grid_origin_x;
  const double grid_origin_y = out.grid_origin_y;
  const bool pub_debug = (layer_type_pub_->get_subscription_count() > 0);
  RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 2000,
                        "overhead components: candidates=%d component_cols=%d",
                        out.overhead_candidates,
                        out.overhead_component_columns);
  const bool pub_ground = (ground_pub_->get_subscription_count() > 0);
  const bool pub_overhead = (overhead_pub_->get_subscription_count() > 0);
  // 1. Publish atomic OccupancyGrid for RogTerrainLayer
  nav_msgs::msg::OccupancyGrid grid_msg;
  grid_msg.header.frame_id = config_.odom_frame;
  grid_msg.header.stamp = stamp;
  grid_msg.info.map_load_time = stamp;
  grid_msg.info.resolution = static_cast<float>(resolution_);
  grid_msg.info.width = static_cast<uint32_t>(nx_);
  grid_msg.info.height = static_cast<uint32_t>(ny_);
  grid_msg.info.origin.position.x = grid_origin_x;
  grid_msg.info.origin.position.y = grid_origin_y;
  grid_msg.info.origin.position.z = out.grid_origin_z;
  grid_msg.info.origin.orientation.w = 1.0;
  grid_msg.data = std::move(out.terrain_grid);
  terrain_grid_pub_->publish(grid_msg);

  // 2. Publish obstacle_points (for slam:=True & diagnostics)
  sensor_msgs::msg::PointCloud2 o_msg;
  fillXYZCloud(out.obstacle_points, config_.odom_frame, stamp, o_msg);
  obstacle_pub_->publish(o_msg);

  // 3. Publish optional debug/ground/overhead clouds only when subscribed
  if (pub_debug) {
    sensor_msgs::msg::PointCloud2 dbg_msg;
    dbg_msg.header.frame_id = config_.odom_frame;
    dbg_msg.header.stamp = stamp;
    dbg_msg.height = 1;
    dbg_msg.width = static_cast<uint32_t>(out.debug_points.size());
    dbg_msg.is_dense = true;
    sensor_msgs::PointCloud2Modifier dbg_mod(dbg_msg);
    dbg_mod.setPointCloud2Fields(4, "x", 1,
                                 sensor_msgs::msg::PointField::FLOAT32, "y", 1,
                                 sensor_msgs::msg::PointField::FLOAT32, "z", 1,
                                 sensor_msgs::msg::PointField::FLOAT32, "rgb",
                                 1, sensor_msgs::msg::PointField::FLOAT32);
    dbg_mod.resize(out.debug_points.size());
    sensor_msgs::PointCloud2Iterator<float> dx(dbg_msg, "x"), dy(dbg_msg, "y"),
        dz(dbg_msg, "z"), drgb(dbg_msg, "rgb");
    for (const auto &pt : out.debug_points) {
      *dx = pt[0];
      *dy = pt[1];
      *dz = pt[2];
      *drgb = pt[3];
      ++dx;
      ++dy;
      ++dz;
      ++drgb;
    }
    layer_type_pub_->publish(dbg_msg);
  }

  if (pub_ground) {
    sensor_msgs::msg::PointCloud2 g_msg;
    fillXYZCloud(out.ground_points, config_.odom_frame, stamp, g_msg);
    ground_pub_->publish(g_msg);
  }

  if (pub_overhead) {
    sensor_msgs::msg::PointCloud2 ov_msg;
    fillXYZCloud(out.overhead_points, config_.odom_frame, stamp, ov_msg);
    overhead_pub_->publish(ov_msg);
  }
}

} // namespace rog_terrain_perception

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(
      std::make_shared<rog_terrain_perception::RogTerrainPerceptionNode>());
  rclcpp::shutdown();
  return 0;
}
