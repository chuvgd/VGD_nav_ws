#include "rog_terrain_perception/rog_terrain_perception_node.hpp"

#include "rog_terrain_perception/ros/parameter_loader.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/exceptions.h"

namespace rog_terrain_perception {

namespace {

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

constexpr bool kBigEndian = __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__;

bool readFieldAsDouble(const uint8_t *base, uint32_t offset, uint8_t datatype,
                       bool swap, double &val) {
  uint8_t bytes[8];
  if (swap) {
    const int n = datatype == sensor_msgs::msg::PointField::FLOAT32 ? 4 : 8;
    std::reverse_copy(base + offset, base + offset + n, bytes);
    base = bytes;
    offset = 0;
  }
  if (datatype == sensor_msgs::msg::PointField::FLOAT32) {
    float f = 0.0f;
    std::memcpy(&f, base + offset, sizeof(float));
    val = static_cast<double>(f);
    return true;
  }
  if (datatype == sensor_msgs::msg::PointField::FLOAT64) {
    std::memcpy(&val, base + offset, sizeof(double));
    return true;
  }
  return false;
}

bool extractXYZFields(const sensor_msgs::msg::PointCloud2 &msg, uint32_t &off_x,
                      uint8_t &type_x, uint32_t &off_y, uint8_t &type_y,
                      uint32_t &off_z, uint8_t &type_z) {
  bool has_x = false, has_y = false, has_z = false;
  auto fieldBytes = [](uint8_t dt) -> uint32_t {
    if (dt == sensor_msgs::msg::PointField::FLOAT32) {
      return 4;
    }
    if (dt == sensor_msgs::msg::PointField::FLOAT64) {
      return 8;
    }
    return 0;
  };
  for (const auto &f : msg.fields) {
    const uint32_t sz = fieldBytes(f.datatype);
    if (sz == 0 || f.count != 1 || sz > msg.point_step ||
        f.offset > msg.point_step - sz) {
      continue;
    }
    if (f.name == "x") {
      off_x = f.offset;
      type_x = f.datatype;
      has_x = true;
    } else if (f.name == "y") {
      off_y = f.offset;
      type_y = f.datatype;
      has_y = true;
    } else if (f.name == "z") {
      off_z = f.offset;
      type_z = f.datatype;
      has_z = true;
    }
  }
  return has_x && has_y && has_z;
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
      config_.terrain_grid_topic, rclcpp::QoS(1).reliable());
  ground_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      config_.ground_topic, rclcpp::SensorDataQoS());
  obstacle_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      config_.obstacle_topic, rclcpp::SensorDataQoS());
  overhead_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      config_.overhead_topic, rclcpp::SensorDataQoS());
  layer_type_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      config_.layer_type_topic, rclcpp::QoS(5).reliable());

  const auto semantic_topic =
      declare_parameter<std::string>("semantic_topic", "");
  if (!semantic_topic.empty())
    semantic_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        semantic_topic, rclcpp::SensorDataQoS());

  param_cb_handle_ = add_on_set_parameters_callback(std::bind(
      &RogTerrainPerceptionNode::onParametersSet, this, std::placeholders::_1));

  cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      config_.cloud_topic, rclcpp::SensorDataQoS(),
      std::bind(&RogTerrainPerceptionNode::cloudCallback, this,
                std::placeholders::_1));

  RCLCPP_INFO(
      get_logger(),
      "RogTerrainPerceptionNode V3 (Bitboard Multi-Layer) started: cloud=%s "
      "odom=%s grid=%dx%dx%d (res_xy=%.3fm, res_z=%.3fm, emit_free=%s, "
      "obstacle_topic=%s)",
      config_.cloud_topic.c_str(), config_.odom_frame.c_str(),
      pipeline_.width(), pipeline_.height(), pipeline_.depth(),
      pipeline_.resolution(), pipeline_.resolutionZ(),
      config_.emit_free_cells ? "true" : "false",
      config_.obstacle_topic.c_str());
  if (pipeline_.depthClamped()) {
    RCLCPP_WARN(get_logger(),
                "Z-grid depth was clamped from %d to %d voxels (%.2fm span)",
                pipeline_.requestedDepth(), pipeline_.depth(),
                pipeline_.depth() * pipeline_.resolutionZ());
  }
}

rcl_interfaces::msg::SetParametersResult
RogTerrainPerceptionNode::onParametersSet(
    const std::vector<rclcpp::Parameter> &params) {
  rcl_interfaces::msg::SetParametersResult res;
  std::lock_guard<std::mutex> lock(mutex_);
  std::string reason;
  if (!applyRuntimeParameterUpdates(params, config_, reason)) {
    res.successful = false;
    res.reason = reason;
    return res;
  }
  pipeline_.updateRuntimeConfig(config_);
  res.successful = true;
  return res;
}

void RogTerrainPerceptionNode::cloudCallback(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
  if (!msg || msg->data.empty() || msg->point_step == 0) {
    return;
  }

  uint32_t off_x = 0, off_y = 0, off_z = 0;
  uint8_t type_x = 0, type_y = 0, type_z = 0;
  if (!extractXYZFields(*msg, off_x, type_x, off_y, type_y, off_z, type_z)) {
    RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Dropping cloud: missing valid FLOAT32/FLOAT64 x/y/z fields");
    return;
  }

  // Strict TF lookup: never silently pass TimePointZero.
  const rclcpp::Time cloud_stamp(msg->header.stamp);
  if (cloud_stamp.nanoseconds() == 0) {
    RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Cloud arrived with zero timestamp; using node clock for TF lookup");
  }
  const rclcpp::Time effective_stamp =
      (cloud_stamp.nanoseconds() > 0) ? cloud_stamp : this->get_clock()->now();
  const double stamp_sec = effective_stamp.seconds();

  double tf_timeout = 0.1;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    tf_timeout = config_.tf_timeout;
  }

  const bool need_transform = (msg->header.frame_id != config_.odom_frame);
  Eigen::Isometry3d cloud_to_odom = Eigen::Isometry3d::Identity();
  if (need_transform) {
    try {
      auto tf_msg = tf_buffer_->lookupTransform(
          config_.odom_frame, msg->header.frame_id, effective_stamp,
          rclcpp::Duration::from_seconds(tf_timeout));
      const auto &t = tf_msg.transform.translation;
      const auto &q = tf_msg.transform.rotation;
      cloud_to_odom.linear() = Eigen::Quaterniond(q.w, q.x, q.y, q.z)
                                   .normalized()
                                   .toRotationMatrix();
      cloud_to_odom.translation() = Eigen::Vector3d(t.x, t.y, t.z);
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
        config_.odom_frame, config_.robot_frame, effective_stamp,
        rclcpp::Duration::from_seconds(tf_timeout));
    r_x = tf_rob.transform.translation.x;
    r_y = tf_rob.transform.translation.y;
    r_z = tf_rob.transform.translation.z;
    // World-frame tangent plane of the chassis at the cloud timestamp.
    const auto &q = tf_rob.transform.rotation;
    const double nz = 1 - 2 * (q.x * q.x + q.y * q.y);
    pipeline_input_.grade_x = nz > 0.9 ? -2 * (q.x * q.z + q.w * q.y) / nz : 0;
    pipeline_input_.grade_y = nz > 0.9 ? -2 * (q.y * q.z - q.w * q.x) / nz : 0;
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
    const double sensor_timeout = std::min(tf_timeout, 0.02);
    auto tf_sens = tf_buffer_->lookupTransform(
        config_.odom_frame, config_.sensor_frame, effective_stamp,
        rclcpp::Duration::from_seconds(sensor_timeout));
    sx = tf_sens.transform.translation.x;
    sy = tf_sens.transform.translation.y;
    sz = tf_sens.transform.translation.z;
    have_sensor_origin = true;
  } catch (const tf2::TransformException &ex) {
    have_sensor_origin = false;
    RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Failed TF %s -> %s (%s); raycasting disabled for this frame",
        config_.odom_frame.c_str(), config_.sensor_frame.c_str(), ex.what());
  }

  std::lock_guard<std::mutex> lock(mutex_);
  // Organised clouds may carry padding after each row.
  if (!msg->width || !msg->height ||
      msg->width > msg->row_step / msg->point_step ||
      size_t(msg->row_step) * msg->height > msg->data.size()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                         "Dropping cloud: inconsistent PointCloud2 dimensions");
    return;
  }
  const bool swap = msg->is_bigendian != kBigEndian;
  const size_t total_points = size_t(msg->width) * msg->height;
  auto &points = pipeline_input_.points_odom;
  points.clear();
  if (points.capacity() < total_points) {
    points.reserve(total_points);
  }

  const uint8_t *raw = msg->data.data();
  const size_t step = static_cast<size_t>(msg->point_step);
  const Eigen::Matrix3d rot = cloud_to_odom.linear();
  const Eigen::Vector3d trans = cloud_to_odom.translation();
  for (size_t row = 0; row < msg->height; ++row) {
    const uint8_t *line = raw + row * msg->row_step;
    for (size_t i = 0; i < msg->width; ++i) {
      const uint8_t *pbase = line + i * step;
      double fx = 0.0, fy = 0.0, fz = 0.0;
      if (!readFieldAsDouble(pbase, off_x, type_x, swap, fx) ||
          !readFieldAsDouble(pbase, off_y, type_y, swap, fy) ||
          !readFieldAsDouble(pbase, off_z, type_z, swap, fz)) {
        continue;
      }
      if (!std::isfinite(fx) || !std::isfinite(fy) || !std::isfinite(fz)) {
        continue;
      }
      Eigen::Vector3d p(fx, fy, fz);
      if (need_transform) {
        p = rot * p + trans;
      }
      points.push_back(p);
    }
  }

  const bool pub_debug = (layer_type_pub_->get_subscription_count() > 0);
  const bool pub_ground = (ground_pub_->get_subscription_count() > 0);
  const bool pub_overhead = (overhead_pub_->get_subscription_count() > 0);

  pipeline_input_.have_sensor_origin = have_sensor_origin;
  pipeline_input_.sx = sx;
  pipeline_input_.sy = sy;
  pipeline_input_.sz = sz;
  pipeline_input_.rx = r_x;
  pipeline_input_.ry = r_y;
  pipeline_input_.rz = r_z;
  pipeline_input_.stamp_sec = stamp_sec;
  pipeline_input_.pub_debug = pub_debug;
  pipeline_input_.pub_semantic =
      semantic_pub_ && semantic_pub_->get_subscription_count() > 0;
  pipeline_input_.pub_ground = pub_ground;
  pipeline_input_.pub_overhead = pub_overhead;

  pipeline_.processCloud(pipeline_input_, pipeline_output_);
  if (pipeline_output_.valid) {
    publishOutput(effective_stamp, r_z, pub_debug, pub_ground, pub_overhead,
                  pipeline_output_);
  }
}

void RogTerrainPerceptionNode::publishOutput(
    const rclcpp::Time &stamp, double r_z, bool pub_debug, bool pub_ground,
    bool pub_overhead, pipeline::TerrainPipelineOutput &out) {
  const auto &tm = out.timings;
  RCLCPP_DEBUG_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "V3 timing: total=%.2fms (hits=%.2f ray=%.2f[%zu] decay=%.2f "
      "layers=%.2f bfs=%.2f slope=%.2f proj=%.2f) obs=%zu",
      tm.total_us * 1e-3, tm.pass1_hits_us * 1e-3, tm.pass2_raycast_us * 1e-3,
      tm.ray_count, tm.decay_us * 1e-3, tm.layer_extract_us * 1e-3,
      tm.bfs_traversability_us * 1e-3, tm.slope_drop_us * 1e-3,
      tm.temporal_project_us * 1e-3, out.obstacle_points.size());

  // 1. Publish OccupancyGrid via unique_ptr move (zero-copy when composed).
  auto grid_msg = std::make_unique<nav_msgs::msg::OccupancyGrid>();
  grid_msg->header.frame_id = config_.odom_frame;
  grid_msg->header.stamp = stamp;
  grid_msg->info.map_load_time = stamp;
  grid_msg->info.resolution = static_cast<float>(out.resolution);
  grid_msg->info.width = static_cast<uint32_t>(out.width);
  grid_msg->info.height = static_cast<uint32_t>(out.height);
  grid_msg->info.origin.position.x = out.grid_origin_x;
  grid_msg->info.origin.position.y = out.grid_origin_y;
  grid_msg->info.origin.position.z = r_z;
  grid_msg->info.origin.orientation.w = 1.0;
  grid_msg->data = std::move(out.terrain_grid);
  terrain_grid_pub_->publish(std::move(grid_msg));

  // 2. Publish obstacle_points (direct drop-in for HERO FastLayer & SLAM
  //    pointcloud_to_laserscan; lethal-only, excludes soft slopes).
  auto o_msg = std::make_unique<sensor_msgs::msg::PointCloud2>();
  fillXYZCloud(out.obstacle_points, config_.odom_frame, stamp, *o_msg);
  obstacle_pub_->publish(std::move(o_msg));

  // 3. Publish optional debug/ground/overhead clouds only when subscribed.
  if (semantic_pub_ && pipeline_input_.pub_semantic) {
    using Field = sensor_msgs::msg::PointField;
    auto msg = std::make_unique<sensor_msgs::msg::PointCloud2>();
    msg->header.frame_id = config_.odom_frame;
    msg->header.stamp = stamp;
    msg->height = 1;
    msg->is_bigendian = kBigEndian;
    msg->is_dense = false;
    sensor_msgs::PointCloud2Modifier mod(*msg);
    mod.setPointCloud2Fields(
        11, "x", 1, Field::FLOAT32, "y", 1, Field::FLOAT32, "z", 1,
        Field::FLOAT32, "ground_z", 1, Field::FLOAT32, "z_min", 1,
        Field::FLOAT32, "z_max", 1, Field::FLOAT32, "occupancy", 1,
        Field::FLOAT32, "label", 1, Field::UINT8, "cost", 1, Field::INT8,
        "occupied_bins", 1, Field::UINT8, "flags", 1, Field::UINT8);
    mod.resize(out.semantic_points.size());
    if (!out.semantic_points.empty())
      std::memcpy(msg->data.data(), out.semantic_points.data(),
                  out.semantic_points.size() * sizeof(SemanticPoint));
    semantic_pub_->publish(std::move(msg));
  }
  if (pub_debug) {
    auto dbg_msg = std::make_unique<sensor_msgs::msg::PointCloud2>();
    dbg_msg->header.frame_id = config_.odom_frame;
    dbg_msg->header.stamp = stamp;
    dbg_msg->height = 1;
    dbg_msg->width = static_cast<uint32_t>(out.debug_points.size());
    dbg_msg->is_dense = true;
    sensor_msgs::PointCloud2Modifier dbg_mod(*dbg_msg);
    dbg_mod.setPointCloud2Fields(4, "x", 1,
                                 sensor_msgs::msg::PointField::FLOAT32, "y", 1,
                                 sensor_msgs::msg::PointField::FLOAT32, "z", 1,
                                 sensor_msgs::msg::PointField::FLOAT32, "rgb",
                                 1, sensor_msgs::msg::PointField::FLOAT32);
    dbg_mod.resize(out.debug_points.size());
    sensor_msgs::PointCloud2Iterator<float> dx(*dbg_msg, "x"),
        dy(*dbg_msg, "y"), dz(*dbg_msg, "z"), drgb(*dbg_msg, "rgb");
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
    layer_type_pub_->publish(std::move(dbg_msg));
  }

  if (pub_ground) {
    auto g_msg = std::make_unique<sensor_msgs::msg::PointCloud2>();
    fillXYZCloud(out.ground_points, config_.odom_frame, stamp, *g_msg);
    ground_pub_->publish(std::move(g_msg));
  }

  if (pub_overhead) {
    auto ov_msg = std::make_unique<sensor_msgs::msg::PointCloud2>();
    fillXYZCloud(out.overhead_points, config_.odom_frame, stamp, *ov_msg);
    overhead_pub_->publish(std::move(ov_msg));
  }
}

} // namespace rog_terrain_perception

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(
    rog_terrain_perception::RogTerrainPerceptionNode)
