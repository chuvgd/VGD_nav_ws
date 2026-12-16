#include "rog_terrain_perception/rog_terrain_perception_node.hpp"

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

// Fill small vertical gaps between occupied voxels in one column.  A sparse
// 32-line / Mid-360 ring can leave a 1-3 voxel hole in a solid wall; closing
// those small holes keeps the wall "solid" without bridging the much larger
// hollow gap of a tunnel/overhead beam.
inline uint64_t closeVerticalMask(uint64_t mask, int nz, int max_gap_cells) {
  if (mask == 0 || max_gap_cells <= 0 || nz <= 1) {
    return mask;
  }
  uint64_t closed = mask;
  int prev = -1;
  for (int zi = 0; zi < nz; ++zi) {
    if ((mask & (uint64_t{1} << zi)) == 0) {
      continue;
    }
    if (prev >= 0) {
      const int gap = zi - prev - 1;
      if (gap > 0 && gap <= max_gap_cells) {
        for (int j = prev + 1; j < zi; ++j) {
          closed |= (uint64_t{1} << j);
        }
      }
    }
    prev = zi;
  }
  return closed;
}

inline bool computeAngularBin(double dx, double dy, double dz, double dist,
                              int kAzBins, int kElBins, double kElMinDeg,
                              double kElStepDeg, int &az_bin, int &el_bin) {
  if (dist < 1e-4) {
    return false;
  }
  constexpr double kRadToDeg = 180.0 / M_PI;
  const double az_deg = std::atan2(dy, dx) * kRadToDeg + 180.0; // [0, 360)
  const double sin_el = std::clamp(dz / dist, -1.0, 1.0);
  const double el_deg = std::asin(sin_el) * kRadToDeg;
  az_bin = static_cast<int>(std::floor(az_deg)) % kAzBins;
  if (az_bin < 0) {
    az_bin += kAzBins;
  }
  el_bin = static_cast<int>(std::floor((el_deg - kElMinDeg) / kElStepDeg));
  return (el_bin >= 0 && el_bin < kElBins);
}
} // namespace

RogTerrainPerceptionNode::RogTerrainPerceptionNode(
    const rclcpp::NodeOptions &options)
    : Node("rog_terrain_perception", options) {
  cloud_topic_ =
      declare_parameter<std::string>("cloud_topic", "registered_scan");
  odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
  sensor_frame_ =
      declare_parameter<std::string>("sensor_frame", "front_mid360");
  robot_frame_ =
      declare_parameter<std::string>("robot_frame", "base_footprint");
  tf_timeout_ = declare_parameter<double>("tf_timeout", 0.1);
  publish_rate_ = declare_parameter<double>("publish_rate", 25.0);

  resolution_ = std::max(0.02, declare_parameter<double>("resolution", 0.05));
  inv_resolution_ = 1.0 / resolution_;
  window_size_x_ = declare_parameter<double>("window_size_x", 12.0);
  window_size_y_ = declare_parameter<double>("window_size_y", 12.0);
  window_size_z_ = declare_parameter<double>("window_size_z", 3.0);
  z_lower_margin_ = declare_parameter<double>("z_lower_margin", 0.80);

  l_hit_ = declare_parameter<int>("l_hit", 22);
  l_miss_ = declare_parameter<int>("l_miss", 20);
  // Backward-compatible default: if l_miss_ray is not configured, keep the
  // previous shared miss value. Set it smaller in the config to protect static
  // ground/overhead voxels from sparse DDA free rays.
  l_miss_ray_ = declare_parameter<int>("l_miss_ray", l_miss_);
  l_min_ = declare_parameter<int>("l_min", -15);
  l_max_ = declare_parameter<int>("l_max", 45);
  l_occ_thresh_ = declare_parameter<int>("l_occ_thresh", 20);

  ground_decay_keep_ = declare_parameter<double>("ground_decay_keep", 6.0);
  ground_decay_clear_ = declare_parameter<double>("ground_decay_clear", 12.0);
  body_decay_keep_ = declare_parameter<double>("body_decay_keep", 0.7);
  body_decay_clear_ = declare_parameter<double>("body_decay_clear", 1.3);

  enable_angular_clearing_ =
      declare_parameter<bool>("enable_angular_clearing", true);
  angular_clear_range_ = declare_parameter<double>("angular_clear_range", 6.0);
  angular_clear_margin_ =
      declare_parameter<double>("angular_clear_margin", 0.25);
  angular_clear_min_age_ =
      declare_parameter<double>("angular_clear_min_age", 0.40);

  min_clearance_ = declare_parameter<double>("min_clearance", 0.10);
  robot_height_ = declare_parameter<double>("robot_height", 0.235);
  overhead_max_height_ = declare_parameter<double>("overhead_max_height", 1.20);
  max_slope_deg_ = declare_parameter<double>("max_slope_deg", 22.0);
  step_height_thresh_ = declare_parameter<double>("step_height_thresh", 0.11);
  max_drop_height_ = declare_parameter<double>("max_drop_height", 0.14);
  drop_slope_tan_ = declare_parameter<double>("drop_slope_tan", 0.45);
  drop_lookahead_dist_ = declare_parameter<double>("drop_lookahead_dist", 0.40);
  terrain_analysis_max_range_ =
      declare_parameter<double>("terrain_analysis_max_range", 3.2);
  min_body_obs_neighbors_ = declare_parameter<int>("min_body_obs_neighbors", 1);
  max_data_range_ = declare_parameter<double>("max_data_range", 10.0);
  self_filter_radius_ = declare_parameter<double>("self_filter_radius", 0.50);
  self_filter_height_ = declare_parameter<double>("self_filter_height", 0.65);
  semantic_memory_ttl_ = declare_parameter<double>("semantic_memory_ttl", 25.0);
  enable_raycasting_ = declare_parameter<bool>("enable_raycasting", true);

  enable_column_projection_ =
      declare_parameter<bool>("enable_column_projection", false);
  column_gap_fill_ = declare_parameter<double>("column_gap_fill", 0.15);
  column_min_observed_ = declare_parameter<int>("column_min_observed", 2);
  column_surface_height_delta_max_ =
      declare_parameter<double>("column_surface_height_delta_max", 0.25);
  column_wall_height_delta_min_ =
      declare_parameter<double>("column_wall_height_delta_min", 0.50);
  column_wall_occupancy_ratio_min_ =
      declare_parameter<double>("column_wall_occupancy_ratio_min", 0.80);
  column_tunnel_occupancy_ratio_max_ =
      declare_parameter<double>("column_tunnel_occupancy_ratio_max", 0.60);
  column_semantic_hold_ =
      declare_parameter<double>("column_semantic_hold", 0.0);

  nx_ =
      std::max(20, static_cast<int>(std::round(window_size_x_ / resolution_)));
  ny_ =
      std::max(20, static_cast<int>(std::round(window_size_y_ / resolution_)));
  // Clamp nz_ to 64 so every vertical column fits in a 64-bit occupancy mask
  nz_ = std::clamp(static_cast<int>(std::round(window_size_z_ / resolution_)),
                   10, 64);
  half_nx_ = nx_ / 2;
  half_ny_ = ny_ / 2;

  const size_t total_cols = static_cast<size_t>(nx_) * static_cast<size_t>(ny_);
  const size_t total_voxels = total_cols * static_cast<size_t>(nz_);
  log_odds_.assign(total_voxels, 0);
  last_hit_frame_.assign(total_voxels, 0);
  last_miss_frame_.assign(total_voxels, 0);
  last_hit_time_.assign(total_voxels, 0.0f);
  last_miss_time_.assign(total_voxels, -1e6f);
  col_occ_count_.assign(total_cols, 0);
  obs_confirm_cnt_.assign(total_cols, 0);
  obs_active_.assign(total_cols, 0);
  obs_sem_.assign(total_cols, static_cast<uint8_t>(SemanticType::UNKNOWN));
  obs_z_.assign(total_cols, 0.0f);
  ov_confirm_cnt_.assign(total_cols, 0);
  ov_active_.assign(total_cols, 0);
  ov_z_.assign(total_cols, 0.0f);
  mem_sem_.assign(total_cols, 0);
  mem_last_seen_t_.assign(total_cols, -1e6f);

  bin_max_range_.assign(static_cast<size_t>(kAzBins * kElBins), 0.0f);

  // Preallocate reusable per-frame scratch buffers
  wz_lut_.resize(static_cast<size_t>(nz_));
  z_world_lut_.resize(static_cast<size_t>(nz_));
  cols_.resize(total_cols);
  ground_z_.resize(total_cols, 0.0);
  ground_z_smooth_.resize(total_cols, 0.0);
  ground_valid_.resize(total_cols, 0);
  ground_gap_dist_.resize(total_cols, 255);
  bfs_queue_.reserve(total_cols);
  float_visited_.resize(total_cols, 0);
  float_comp_cells_.reserve(1024);
  raw_body_obs_.resize(total_cols, 0);
  z_smooth_.resize(total_cols, 0.0);
  z_smooth_valid_.resize(total_cols, 0);
  sem_grid_.resize(total_cols, SemanticType::UNKNOWN);
  active_obs_grid_.resize(total_cols, 0);
  terrain_grid_buf_.resize(total_cols, -1);
  ground_pts_buf_.reserve(8192);
  obs_pts_buf_.reserve(4096);
  overhead_pts_buf_.reserve(1024);
  debug_pts_buf_.reserve(8192);

  // Precompute 5x5 neighbor distance LUT once
  for (int dx = -kSlopeRadius; dx <= kSlopeRadius; ++dx) {
    for (int dy = -kSlopeRadius; dy <= kSlopeRadius; ++dy) {
      const int idx = (dx + kSlopeRadius) * kSlopeSize + (dy + kSlopeRadius);
      nbr_dist_lut_[static_cast<size_t>(idx)] =
          std::hypot(static_cast<double>(dx), static_cast<double>(dy)) *
          resolution_;
    }
  }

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
      cloud_topic_, rclcpp::SensorDataQoS(),
      std::bind(&RogTerrainPerceptionNode::cloudCallback, this,
                std::placeholders::_1));

  RCLCPP_INFO(get_logger(),
              "RogTerrainPerceptionNode V2 (event-driven) started: cloud=%s "
              "odom=%s grid=%dx%dx%d (res=%.2fm, z_margin=%.2fm)",
              cloud_topic_.c_str(), odom_frame_.c_str(), nx_, ny_, nz_,
              resolution_, z_lower_margin_);
}

size_t RogTerrainPerceptionNode::colIndex(int gx, int gy) const {
  const int wx = wrapCoord(gx, nx_);
  const int wy = wrapCoord(gy, ny_);
  return static_cast<size_t>(wx) * static_cast<size_t>(ny_) +
         static_cast<size_t>(wy);
}

void RogTerrainPerceptionNode::clearVoxel(int gx, int gy, int gz) {
  const int wx = wrapCoord(gx, nx_);
  const int wy = wrapCoord(gy, ny_);
  const int wz = wrapCoord(gz, nz_);
  const size_t cidx = static_cast<size_t>(wx) * static_cast<size_t>(ny_) +
                      static_cast<size_t>(wy);
  const size_t idx = cidx * static_cast<size_t>(nz_) + static_cast<size_t>(wz);
  if (log_odds_[idx] >= l_occ_thresh_ && col_occ_count_[cidx] > 0) {
    col_occ_count_[cidx]--;
  }
  log_odds_[idx] = 0;
  last_hit_frame_[idx] = 0;
  last_miss_frame_[idx] = 0;
  last_hit_time_[idx] = 0.0f;
  last_miss_time_[idx] = -1e6f;
}

void RogTerrainPerceptionNode::clearSelfCylinder(double rx, double ry,
                                                 double rz) {
  const int r_cells =
      static_cast<int>(std::ceil(self_filter_radius_ * inv_resolution_));
  const int cx = static_cast<int>(std::floor(rx * inv_resolution_));
  const int cy = static_cast<int>(std::floor(ry * inv_resolution_));
  const int z_lo = std::max(
      origin_gz_, static_cast<int>(std::floor((rz + 0.05) * inv_resolution_)));
  const int z_hi = std::min(origin_gz_ + nz_ - 1,
                            static_cast<int>(std::floor(
                                (rz + self_filter_height_) * inv_resolution_)));
  if (z_lo > z_hi) {
    return;
  }

  const double r_sq = self_filter_radius_ * self_filter_radius_;
  const int x_lo = std::max(origin_gx_, cx - r_cells);
  const int x_hi = std::min(origin_gx_ + nx_ - 1, cx + r_cells);
  const int y_lo = std::max(origin_gy_, cy - r_cells);
  const int y_hi = std::min(origin_gy_ + ny_ - 1, cy + r_cells);

  for (int gx = x_lo; gx <= x_hi; ++gx) {
    const double wx = (static_cast<double>(gx) + 0.5) * resolution_;
    const double dx = wx - rx;
    for (int gy = y_lo; gy <= y_hi; ++gy) {
      const double wy = (static_cast<double>(gy) + 0.5) * resolution_;
      const double dy = wy - ry;
      if (dx * dx + dy * dy > r_sq) {
        continue;
      }
      const size_t cidx = colIndex(gx, gy);
      obs_confirm_cnt_[cidx] = 0;
      obs_active_[cidx] = 0;
      ov_confirm_cnt_[cidx] = 0;
      ov_active_[cidx] = 0;
      mem_sem_[cidx] = 0;
      mem_last_seen_t_[cidx] = -1e6f;
      if (col_occ_count_[cidx] == 0) {
        continue;
      }
      const size_t base_idx = cidx * static_cast<size_t>(nz_);
      for (int gz = z_lo; gz <= z_hi; ++gz) {
        const size_t vidx = base_idx + static_cast<size_t>(wrapCoord(gz, nz_));
        if (log_odds_[vidx] >= l_occ_thresh_ && col_occ_count_[cidx] > 0) {
          col_occ_count_[cidx]--;
        }
        if (log_odds_[vidx] > 0) {
          log_odds_[vidx] = 0;
          last_hit_time_[vidx] = 0.0f;
        }
      }
    }
  }
}

void RogTerrainPerceptionNode::slideWindow(int new_gx, int new_gy, int new_gz) {
  if (!window_initialized_) {
    origin_gx_ = new_gx;
    origin_gy_ = new_gy;
    origin_gz_ = new_gz;
    window_initialized_ = true;
    return;
  }

  const int dx = new_gx - origin_gx_;
  const int dy = new_gy - origin_gy_;
  const int dz = new_gz - origin_gz_;

  if (std::abs(dx) >= nx_ || std::abs(dy) >= ny_ || std::abs(dz) >= nz_) {
    std::fill(log_odds_.begin(), log_odds_.end(), 0);
    std::fill(last_hit_frame_.begin(), last_hit_frame_.end(), 0);
    std::fill(last_miss_frame_.begin(), last_miss_frame_.end(), 0);
    std::fill(last_hit_time_.begin(), last_hit_time_.end(), 0.0f);
    std::fill(last_miss_time_.begin(), last_miss_time_.end(), -1e6f);
    std::fill(col_occ_count_.begin(), col_occ_count_.end(), 0);
    std::fill(obs_confirm_cnt_.begin(), obs_confirm_cnt_.end(), 0);
    std::fill(obs_active_.begin(), obs_active_.end(), 0);
    std::fill(obs_sem_.begin(), obs_sem_.end(),
              static_cast<uint8_t>(SemanticType::UNKNOWN));
    std::fill(ov_confirm_cnt_.begin(), ov_confirm_cnt_.end(), 0);
    std::fill(ov_active_.begin(), ov_active_.end(), 0);
    std::fill(mem_sem_.begin(), mem_sem_.end(), 0);
    std::fill(mem_last_seen_t_.begin(), mem_last_seen_t_.end(), -1e6f);
    origin_gx_ = new_gx;
    origin_gy_ = new_gy;
    origin_gz_ = new_gz;
    return;
  }

  if (dx > 0) {
    for (int x = origin_gx_; x < origin_gx_ + dx; ++x)
      for (int y = origin_gy_; y < origin_gy_ + ny_; ++y) {
        const size_t cidx = colIndex(x, y);
        obs_confirm_cnt_[cidx] = 0;
        obs_active_[cidx] = 0;
        ov_confirm_cnt_[cidx] = 0;
        ov_active_[cidx] = 0;
        mem_sem_[cidx] = 0;
        mem_last_seen_t_[cidx] = -1e6f;
        for (int z = origin_gz_; z < origin_gz_ + nz_; ++z)
          clearVoxel(x, y, z);
      }
  } else if (dx < 0) {
    for (int x = origin_gx_ + nx_ + dx; x < origin_gx_ + nx_; ++x)
      for (int y = origin_gy_; y < origin_gy_ + ny_; ++y) {
        const size_t cidx = colIndex(x, y);
        obs_confirm_cnt_[cidx] = 0;
        obs_active_[cidx] = 0;
        ov_confirm_cnt_[cidx] = 0;
        ov_active_[cidx] = 0;
        mem_sem_[cidx] = 0;
        mem_last_seen_t_[cidx] = -1e6f;
        for (int z = origin_gz_; z < origin_gz_ + nz_; ++z)
          clearVoxel(x, y, z);
      }
  }

  if (dy > 0) {
    for (int x = new_gx; x < new_gx + nx_; ++x)
      for (int y = origin_gy_; y < origin_gy_ + dy; ++y) {
        const size_t cidx = colIndex(x, y);
        obs_confirm_cnt_[cidx] = 0;
        obs_active_[cidx] = 0;
        ov_confirm_cnt_[cidx] = 0;
        ov_active_[cidx] = 0;
        mem_sem_[cidx] = 0;
        mem_last_seen_t_[cidx] = -1e6f;
        for (int z = origin_gz_; z < origin_gz_ + nz_; ++z)
          clearVoxel(x, y, z);
      }
  } else if (dy < 0) {
    for (int x = new_gx; x < new_gx + nx_; ++x)
      for (int y = origin_gy_ + ny_ + dy; y < origin_gy_ + ny_; ++y) {
        const size_t cidx = colIndex(x, y);
        obs_confirm_cnt_[cidx] = 0;
        obs_active_[cidx] = 0;
        ov_confirm_cnt_[cidx] = 0;
        ov_active_[cidx] = 0;
        mem_sem_[cidx] = 0;
        mem_last_seen_t_[cidx] = -1e6f;
        for (int z = origin_gz_; z < origin_gz_ + nz_; ++z)
          clearVoxel(x, y, z);
      }
  }

  if (dz > 0) {
    for (int x = new_gx; x < new_gx + nx_; ++x)
      for (int y = new_gy; y < new_gy + ny_; ++y)
        for (int z = origin_gz_; z < origin_gz_ + dz; ++z)
          clearVoxel(x, y, z);
  } else if (dz < 0) {
    for (int x = new_gx; x < new_gx + nx_; ++x)
      for (int y = new_gy; y < new_gy + ny_; ++y)
        for (int z = origin_gz_ + nz_ + dz; z < origin_gz_ + nz_; ++z)
          clearVoxel(x, y, z);
  }

  origin_gx_ = new_gx;
  origin_gy_ = new_gy;
  origin_gz_ = new_gz;
}

void RogTerrainPerceptionNode::castRayDDA(double sx, double sy, double sz,
                                          double ex, double ey, double ez,
                                          int egx, int egy, int egz,
                                          bool has_endpoint_hit,
                                          float cur_time_rel) {
  const double dx = ex - sx;
  const double dy = ey - sy;
  const double dz = ez - sz;
  const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
  if (dist < 0.25) {
    return;
  }

  double t_min = 0.25 / dist;
  double t_max =
      has_endpoint_hit ? std::max(0.0, (dist - resolution_ * 1.2) / dist) : 1.0;
  if (t_min >= t_max) {
    return;
  }

  const double min_x = static_cast<double>(origin_gx_) * resolution_;
  const double max_x =
      static_cast<double>(origin_gx_ + nx_) * resolution_ - 1e-6;
  const double min_y = static_cast<double>(origin_gy_) * resolution_;
  const double max_y =
      static_cast<double>(origin_gy_ + ny_) * resolution_ - 1e-6;
  const double min_z = static_cast<double>(origin_gz_) * resolution_;
  const double max_z =
      static_cast<double>(origin_gz_ + nz_) * resolution_ - 1e-6;

  auto clipAxis = [&](double s, double d, double lo, double hi) -> bool {
    if (std::abs(d) < 1e-9) {
      return (s >= lo && s <= hi);
    }
    const double inv_d = 1.0 / d;
    double t0 = (lo - s) * inv_d;
    double t1 = (hi - s) * inv_d;
    if (t0 > t1) {
      std::swap(t0, t1);
    }
    if (t0 > t_min) {
      t_min = t0;
    }
    if (t1 < t_max) {
      t_max = t1;
    }
    return t_min < t_max;
  };

  if (!clipAxis(sx, dx, min_x, max_x) || !clipAxis(sy, dy, min_y, max_y) ||
      !clipAxis(sz, dz, min_z, max_z)) {
    return;
  }

  const double p0x = sx + dx * t_min;
  const double p0y = sy + dy * t_min;
  const double p0z = sz + dz * t_min;
  const double p1x = sx + dx * t_max;
  const double p1y = sy + dy * t_max;
  const double p1z = sz + dz * t_max;

  int gx = std::clamp(static_cast<int>(std::floor(p0x * inv_resolution_)),
                      origin_gx_, origin_gx_ + nx_ - 1);
  int gy = std::clamp(static_cast<int>(std::floor(p0y * inv_resolution_)),
                      origin_gy_, origin_gy_ + ny_ - 1);
  int gz = std::clamp(static_cast<int>(std::floor(p0z * inv_resolution_)),
                      origin_gz_, origin_gz_ + nz_ - 1);

  const int gx_end =
      std::clamp(static_cast<int>(std::floor(p1x * inv_resolution_)),
                 origin_gx_, origin_gx_ + nx_ - 1);
  const int gy_end =
      std::clamp(static_cast<int>(std::floor(p1y * inv_resolution_)),
                 origin_gy_, origin_gy_ + ny_ - 1);
  const int gz_end =
      std::clamp(static_cast<int>(std::floor(p1z * inv_resolution_)),
                 origin_gz_, origin_gz_ + nz_ - 1);

  if (!has_endpoint_hit) {
    const size_t end_vidx =
        colIndex(gx_end, gy_end) * static_cast<size_t>(nz_) +
        static_cast<size_t>(wrapCoord(gz_end, nz_));
    if (last_miss_frame_[end_vidx] == frame_id_ ||
        last_hit_frame_[end_vidx] == frame_id_) {
      return;
    }
  }

  const int step_x = (dx > 1e-9) ? 1 : (dx < -1e-9 ? -1 : 0);
  const int step_y = (dy > 1e-9) ? 1 : (dy < -1e-9 ? -1 : 0);
  const int step_z = (dz > 1e-9) ? 1 : (dz < -1e-9 ? -1 : 0);

  const double t_delta_x = (step_x != 0) ? (resolution_ / std::abs(dx)) : 1e30;
  const double t_delta_y = (step_y != 0) ? (resolution_ / std::abs(dy)) : 1e30;
  const double t_delta_z = (step_z != 0) ? (resolution_ / std::abs(dz)) : 1e30;

  double t_max_x =
      (step_x != 0) ? (((step_x > 0 ? (gx + 1) : gx) * resolution_ - sx) / dx)
                    : 1e30;
  double t_max_y =
      (step_y != 0) ? (((step_y > 0 ? (gy + 1) : gy) * resolution_ - sy) / dy)
                    : 1e30;
  double t_max_z =
      (step_z != 0) ? (((step_z > 0 ? (gz + 1) : gz) * resolution_ - sz) / dz)
                    : 1e30;

  int wx = wrapCoord(gx, nx_);
  int wy = wrapCoord(gy, ny_);
  int wz = wrapCoord(gz, nz_);

  const int max_steps = nx_ + ny_ + nz_;
  const size_t ny_sz = static_cast<size_t>(ny_);
  const size_t nz_sz = static_cast<size_t>(nz_);
  const bool downward_ray = (has_endpoint_hit && dz < -1e-4);
  const double ground_guard_z = ez + 0.08;

  for (int step = 0; step < max_steps; ++step) {
    if (has_endpoint_hit && gx == egx && gy == egy && gz == egz) {
      break;
    }

    // Protect observed ground voxels from grazing downward rays
    const double voxel_z = (static_cast<double>(gz) + 0.5) * resolution_;
    const bool skip_grazing_ground = (downward_ray && voxel_z < ground_guard_z);

    if (!skip_grazing_ground) {
      const size_t cidx =
          static_cast<size_t>(wx) * ny_sz + static_cast<size_t>(wy);
      const size_t vidx = cidx * nz_sz + static_cast<size_t>(wz);
      if (last_hit_frame_[vidx] != frame_id_ &&
          last_miss_frame_[vidx] != frame_id_) {
        last_miss_frame_[vidx] = frame_id_;
        last_miss_time_[vidx] = cur_time_rel;
        const int16_t prev = log_odds_[vidx];
        if (prev > l_min_) {
          const int16_t next = static_cast<int16_t>(
              std::max<int>(l_min_, static_cast<int>(prev) - l_miss_ray_));
          log_odds_[vidx] = next;
          if (prev >= l_occ_thresh_ && next < l_occ_thresh_ &&
              col_occ_count_[cidx] > 0) {
            col_occ_count_[cidx]--;
          }
        }
      }
    }

    if (gx == gx_end && gy == gy_end && gz == gz_end) {
      break;
    }

    if (t_max_x <= t_max_y && t_max_x <= t_max_z) {
      gx += step_x;
      if (gx < origin_gx_ || gx >= origin_gx_ + nx_) {
        break;
      }
      wx += step_x;
      if (wx >= nx_) {
        wx = 0;
      } else if (wx < 0) {
        wx = nx_ - 1;
      }
      t_max_x += t_delta_x;
    } else if (t_max_y <= t_max_z) {
      gy += step_y;
      if (gy < origin_gy_ || gy >= origin_gy_ + ny_) {
        break;
      }
      wy += step_y;
      if (wy >= ny_) {
        wy = 0;
      } else if (wy < 0) {
        wy = ny_ - 1;
      }
      t_max_y += t_delta_y;
    } else {
      gz += step_z;
      if (gz < origin_gz_ || gz >= origin_gz_ + nz_) {
        break;
      }
      wz += step_z;
      if (wz >= nz_) {
        wz = 0;
      } else if (wz < 0) {
        wz = nz_ - 1;
      }
      t_max_z += t_delta_z;
    }
  }
}

void RogTerrainPerceptionNode::clearDynamicObstaclesAngular(
    double sx, double sy, double sz, double r_z, float cur_time_rel) {
  const double max_r_sq = angular_clear_range_ * angular_clear_range_;
  const float margin = static_cast<float>(angular_clear_margin_);
  const float min_age = static_cast<float>(angular_clear_min_age_);
  const size_t ny_sz = static_cast<size_t>(ny_);
  const size_t nz_sz = static_cast<size_t>(nz_);

  for (int i = 0; i < nz_; ++i) {
    const int gz = origin_gz_ + i;
    wz_lut_[static_cast<size_t>(i)] = wrapCoord(gz, nz_);
    z_world_lut_[static_cast<size_t>(i)] =
        (static_cast<double>(gz) + 0.5) * resolution_;
  }

  for (int ix = 0; ix < nx_; ++ix) {
    const int gx = origin_gx_ + ix;
    const double wx = (static_cast<double>(gx) + 0.5) * resolution_;
    const double dx = wx - sx;
    if (dx * dx >= max_r_sq) {
      continue;
    }
    const int wx_idx = wrapCoord(gx, nx_);

    for (int iy = 0; iy < ny_; ++iy) {
      const int gy = origin_gy_ + iy;
      const double wy = (static_cast<double>(gy) + 0.5) * resolution_;
      const double dy = wy - sy;
      const double dxy_sq = dx * dx + dy * dy;
      if (dxy_sq >= max_r_sq || dxy_sq < 0.09) {
        continue;
      }

      const int wy_idx = wrapCoord(gy, ny_);
      const size_t cidx =
          static_cast<size_t>(wx_idx) * ny_sz + static_cast<size_t>(wy_idx);
      if (col_occ_count_[cidx] == 0) {
        continue;
      }

      const size_t base_idx = cidx * nz_sz;
      double col_min_z = std::numeric_limits<double>::max();
      for (int zi = 0; zi < nz_; ++zi) {
        const size_t vidx =
            base_idx + static_cast<size_t>(wz_lut_[static_cast<size_t>(zi)]);
        if (log_odds_[vidx] >= l_occ_thresh_) {
          col_min_z = z_world_lut_[static_cast<size_t>(zi)];
          break;
        }
      }
      if (col_min_z > 1e8) {
        continue;
      }
      // Floor reference for this column: protect ground voxels, clear elevated
      // body voxels even when a dynamic box's front face had no floor hit.
      const double z_floor_est = (col_min_z > r_z + 0.15) ? r_z : col_min_z;
      const double clear_min_z = z_floor_est + min_clearance_;

      for (int zi = 0; zi < nz_; ++zi) {
        const double wz = z_world_lut_[static_cast<size_t>(zi)];
        if (wz <= clear_min_z) {
          continue;
        }
        const size_t vidx =
            base_idx + static_cast<size_t>(wz_lut_[static_cast<size_t>(zi)]);
        if (log_odds_[vidx] < l_occ_thresh_) {
          continue;
        }
        if (last_hit_frame_[vidx] == frame_id_) {
          continue;
        }
        const float age = cur_time_rel - last_hit_time_[vidx];
        if (age < min_age) {
          continue;
        }

        const double dz = wz - sz;
        const double vrange = std::sqrt(dxy_sq + dz * dz);
        int az_bin = 0, el_bin = 0;
        if (!computeAngularBin(dx, dy, dz, vrange, kAzBins, kElBins, kElMinDeg,
                               kElStepDeg, az_bin, el_bin)) {
          continue;
        }
        const float bin_r =
            bin_max_range_[static_cast<size_t>(el_bin * kAzBins + az_bin)];
        if (bin_r > static_cast<float>(vrange) + margin) {
          last_miss_time_[vidx] = cur_time_rel;
          const int16_t prev = log_odds_[vidx];
          const int16_t next = static_cast<int16_t>(
              std::max<int>(l_min_, static_cast<int>(prev) - l_miss_));
          log_odds_[vidx] = next;
          if (prev >= l_occ_thresh_ && next < l_occ_thresh_ &&
              col_occ_count_[cidx] > 0) {
            col_occ_count_[cidx]--;
          }
        }
      }
    }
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
  if (msg->header.frame_id != odom_frame_) {
    try {
      auto tf_msg = tf_buffer_->lookupTransform(
          odom_frame_, msg->header.frame_id, msg->header.stamp,
          tf2::durationFromSec(tf_timeout_));
      tf2::fromMsg(tf_msg.transform, cloud_to_odom);
    } catch (const tf2::TransformException &ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Dropping cloud: failed TF %s -> %s: %s",
                           odom_frame_.c_str(), msg->header.frame_id.c_str(),
                           ex.what());
      return;
    }
  }

  double r_x = 0.0, r_y = 0.0, r_z = 0.0;
  try {
    auto tf_rob = tf_buffer_->lookupTransform(
        odom_frame_, robot_frame_, msg->header.stamp,
        tf2::durationFromSec(tf_timeout_));
    r_x = tf_rob.transform.translation.x;
    r_y = tf_rob.transform.translation.y;
    r_z = tf_rob.transform.translation.z;
  } catch (const tf2::TransformException &ex) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                         "Dropping cloud: failed TF %s -> %s: %s",
                         odom_frame_.c_str(), robot_frame_.c_str(), ex.what());
    return;
  }

  double sx = r_x, sy = r_y, sz = r_z + 0.21;
  bool have_sensor_origin = false;
  try {
    auto tf_sens = tf_buffer_->lookupTransform(
        odom_frame_, sensor_frame_, msg->header.stamp,
        tf2::durationFromSec(tf_timeout_));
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

  bool should_publish = false;
  float cur_time_rel = 0.0f;

  {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!time_origin_set_) {
      time_origin_sec_ = stamp_sec;
      time_origin_set_ = true;
    }
    cur_time_rel = static_cast<float>(stamp_sec - time_origin_sec_);

    const int new_ox =
        static_cast<int>(std::floor(r_x * inv_resolution_)) - half_nx_;
    const int new_oy =
        static_cast<int>(std::floor(r_y * inv_resolution_)) - half_ny_;
    const int new_oz =
        static_cast<int>(std::floor((r_z - z_lower_margin_) * inv_resolution_));
    slideWindow(new_ox, new_oy, new_oz);

    // Actively clear any residual chassis/gimbal voxels inside robot cylinder
    clearSelfCylinder(r_x, r_y, r_z);

    frame_id_++;
    if (frame_id_ == 0) {
      std::fill(last_hit_frame_.begin(), last_hit_frame_.end(), 0);
      std::fill(last_miss_frame_.begin(), last_miss_frame_.end(), 0);
      frame_id_ = 1;
    }

    if (enable_angular_clearing_ && have_sensor_origin) {
      std::fill(bin_max_range_.begin(), bin_max_range_.end(), 0.0f);
    }

    const double max_range_sq = max_data_range_ * max_data_range_;
    const double self_radius_sq = self_filter_radius_ * self_filter_radius_;
    const bool need_transform = (msg->header.frame_id != odom_frame_);

    sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");

    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
      const float fx = *iter_x;
      const float fy = *iter_y;
      const float fz = *iter_z;
      if (!std::isfinite(fx) || !std::isfinite(fy) || !std::isfinite(fz)) {
        continue;
      }

      double px = static_cast<double>(fx);
      double py = static_cast<double>(fy);
      double pz = static_cast<double>(fz);
      if (need_transform) {
        const tf2::Vector3 p = cloud_to_odom(tf2::Vector3(px, py, pz));
        px = p.x();
        py = p.y();
        pz = p.z();
      }

      // Self-robot cylinder filter
      const double rdx = px - r_x;
      const double rdy = py - r_y;
      const double rdz = pz - r_z;
      if (rdx * rdx + rdy * rdy < self_radius_sq && rdz >= -0.25 &&
          rdz <= self_filter_height_) {
        continue;
      }

      const double dx = px - sx;
      const double dy = py - sy;
      const double dz = pz - sz;
      const double dist_sq = dx * dx + dy * dy + dz * dz;
      if (dist_sq < 0.04) {
        continue;
      }

      const double dist = std::sqrt(dist_sq);
      if (enable_angular_clearing_ && have_sensor_origin) {
        int az_bin = 0, el_bin = 0;
        if (computeAngularBin(dx, dy, dz, dist, kAzBins, kElBins, kElMinDeg,
                              kElStepDeg, az_bin, el_bin)) {
          float &bin_r =
              bin_max_range_[static_cast<size_t>(el_bin * kAzBins + az_bin)];
          const float clamped_r =
              static_cast<float>(std::min(dist, max_data_range_));
          if (clamped_r > bin_r) {
            bin_r = clamped_r;
          }
        }
      }

      bool mark_hit = true;
      double ex = px, ey = py, ez = pz;
      if (dist_sq > max_range_sq) {
        mark_hit = false;
        const double scale = max_data_range_ / dist;
        ex = sx + dx * scale;
        ey = sy + dy * scale;
        ez = sz + dz * scale;
      }

      const int egx = static_cast<int>(std::floor(ex * inv_resolution_));
      const int egy = static_cast<int>(std::floor(ey * inv_resolution_));
      const int egz = static_cast<int>(std::floor(ez * inv_resolution_));

      bool has_in_grid_hit = false;
      bool already_cast_to_endpoint = false;
      if (mark_hit && egx >= origin_gx_ && egx < origin_gx_ + nx_ &&
          egy >= origin_gy_ && egy < origin_gy_ + ny_ && egz >= origin_gz_ &&
          egz < origin_gz_ + nz_) {
        has_in_grid_hit = true;
        const size_t cidx = colIndex(egx, egy);
        const size_t eidx = cidx * static_cast<size_t>(nz_) +
                            static_cast<size_t>(wrapCoord(egz, nz_));
        if (last_hit_frame_[eidx] == frame_id_) {
          already_cast_to_endpoint = true;
        } else {
          last_hit_frame_[eidx] = frame_id_;
          last_hit_time_[eidx] = cur_time_rel;
          const int16_t prev = log_odds_[eidx];
          const int16_t next = static_cast<int16_t>(
              std::min<int>(l_max_, static_cast<int>(prev) + l_hit_));
          log_odds_[eidx] = next;
          if (prev < l_occ_thresh_ && next >= l_occ_thresh_) {
            col_occ_count_[cidx]++;
          }
        }
      }

      if (enable_raycasting_ && have_sensor_origin &&
          !already_cast_to_endpoint) {
        castRayDDA(sx, sy, sz, ex, ey, ez, egx, egy, egz, has_in_grid_hit,
                   cur_time_rel);
      }
    }

    if (enable_angular_clearing_ && have_sensor_origin) {
      clearDynamicObstaclesAngular(sx, sy, sz, r_z, cur_time_rel);
    }

    // Event-driven throttle using ROS scan stamp
    const double min_pub_dt = 1.0 / std::max(1.0, publish_rate_);
    if (!has_published_ ||
        (stamp_sec - last_publish_sec_) >= min_pub_dt - 1e-3 ||
        stamp_sec < last_publish_sec_) {
      has_published_ = true;
      last_publish_sec_ = stamp_sec;
      should_publish = true;
    }
  }

  if (should_publish) {
    processAndPublish(effective_stamp, cur_time_rel, r_x, r_y, r_z);
  }
}

void RogTerrainPerceptionNode::processAndPublish(const rclcpp::Time &stamp,
                                                 float cur_time_rel, double r_x,
                                                 double r_y, double r_z) {
  const bool pub_debug = (layer_type_pub_->get_subscription_count() > 0);
  const bool pub_ground = (ground_pub_->get_subscription_count() > 0);
  const bool pub_overhead = (overhead_pub_->get_subscription_count() > 0);

  std::vector<int8_t> terrain_grid_out;
  std::vector<Eigen::Vector3d> ground_pts_out;
  std::vector<Eigen::Vector3d> obs_pts_out;
  std::vector<Eigen::Vector3d> overhead_pts_out;
  std::vector<std::array<float, 4>> debug_pts_out;
  double grid_origin_x = 0.0;
  double grid_origin_y = 0.0;

  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!window_initialized_) {
      return;
    }

    grid_origin_x = static_cast<double>(origin_gx_) * resolution_;
    grid_origin_y = static_cast<double>(origin_gy_) * resolution_;

    const float g_keep_t =
        static_cast<float>(std::max(0.0, ground_decay_keep_));
    const float g_clear_t =
        static_cast<float>(std::max(0.0, ground_decay_clear_));
    const float b_keep_t = static_cast<float>(std::max(0.0, body_decay_keep_));
    const float b_clear_t =
        static_cast<float>(std::max(0.0, body_decay_clear_));

    for (int i = 0; i < nz_; ++i) {
      const int gz = origin_gz_ + i;
      wz_lut_[static_cast<size_t>(i)] = wrapCoord(gz, nz_);
      z_world_lut_[static_cast<size_t>(i)] =
          (static_cast<double>(gz) + 0.5) * resolution_;
    }

    const size_t ny_sz = static_cast<size_t>(ny_);
    const size_t nz_sz = static_cast<size_t>(nz_);
    const size_t total_cols = static_cast<size_t>(nx_) * ny_sz;

    for (size_t i = 0; i < total_cols; ++i) {
      cols_[i].valid = false;
      cols_[i].has_surface = false;
      cols_[i].has_body_obs = false;
      cols_[i].has_lower_body_obs = false;
      cols_[i].has_upper_body_only = false;
      cols_[i].has_overhead = false;
      cols_[i].ground_backed_overhead = false;
      cols_[i].body_occ_cnt = 0;
      cols_[i].col_last_hit_time = 0.0f;
      cols_[i].occ_mask = 0;
      cols_[i].known_mask = 0;
      cols_[i].known_count = 0;
      cols_[i].occ_count = 0;
      cols_[i].z_high = 0.0;
      cols_[i].height_delta = 0.0;
      cols_[i].vertical_occ_ratio = 0.0;
      cols_[i].max_hole = 0.0;
      cols_[i].robot_band_occ = 0;
      cols_[i].robot_band_known = 0;
    }

    // Stage 1: Split temporal decay (ground slow, elevated body faster) +
    // build compact 64-bit vertical occupancy mask per column.
    for (int ix = 0; ix < nx_; ++ix) {
      const int gx = origin_gx_ + ix;
      const int wx_idx = wrapCoord(gx, nx_);
      const double wx = (static_cast<double>(gx) + 0.5) * resolution_;
      const size_t row_off = static_cast<size_t>(ix) * ny_sz;

      for (int iy = 0; iy < ny_; ++iy) {
        const int gy = origin_gy_ + iy;
        const int wy_idx = wrapCoord(gy, ny_);
        const size_t cidx =
            static_cast<size_t>(wx_idx) * ny_sz + static_cast<size_t>(wy_idx);
        if (col_occ_count_[cidx] == 0) {
          continue;
        }

        const size_t base_idx = cidx * nz_sz;
        int first_zi = -1;
        double first_z = 0.0;
        uint64_t mask = 0;
        uint64_t known_mask = 0;
        float max_hit_t = 0.0f;

        for (int zi = 0; zi < nz_; ++zi) {
          const size_t vidx =
              base_idx + static_cast<size_t>(wz_lut_[static_cast<size_t>(zi)]);
          if (log_odds_[vidx] != 0) {
            known_mask |= (uint64_t{1} << zi);
          }
          if (log_odds_[vidx] < l_occ_thresh_) {
            continue;
          }

          const double wz = z_world_lut_[static_cast<size_t>(zi)];
          const bool is_ground_layer =
              (first_zi < 0 && wz <= r_z + 0.45) ||
              (first_zi >= 0 && wz <= first_z + min_clearance_);
          const float keep_t = is_ground_layer ? g_keep_t : b_keep_t;
          const float clear_t = is_ground_layer ? g_clear_t : b_clear_t;

          if (clear_t > 0.0f) {
            float age = cur_time_rel - last_hit_time_[vidx];
            if (age < 0.0f) {
              last_hit_time_[vidx] = cur_time_rel;
              age = 0.0f;
            }
            if (age > clear_t) {
              log_odds_[vidx] = 0;
              last_hit_time_[vidx] = 0.0f;
              if (col_occ_count_[cidx] > 0) {
                col_occ_count_[cidx]--;
              }
              continue;
            } else if (age > keep_t) {
              const int16_t step_decay = is_ground_layer ? 2 : 4;
              const int16_t decayed = static_cast<int16_t>(
                  std::max<int>(0, static_cast<int>(log_odds_[vidx]) -
                                       static_cast<int>(step_decay)));
              log_odds_[vidx] = decayed;
              if (decayed < l_occ_thresh_) {
                if (col_occ_count_[cidx] > 0) {
                  col_occ_count_[cidx]--;
                }
                continue;
              }
            }
          }

          if (first_zi < 0) {
            first_zi = zi;
            first_z = wz;
          }
          mask |= (uint64_t{1} << zi);
          if (last_hit_time_[vidx] > max_hit_t) {
            max_hit_t = last_hit_time_[vidx];
          }
        }

        if (mask != 0) {
          ColInfo &ci = cols_[row_off + static_cast<size_t>(iy)];
          ci.valid = true;
          ci.wx = wx;
          ci.wy = (static_cast<double>(gy) + 0.5) * resolution_;
          ci.z_low = first_z;
          ci.z_surf = first_z;
          ci.col_last_hit_time = max_hit_t;
          ci.occ_mask = mask;
          ci.known_mask = known_mask;
          ci.known_count = __builtin_popcountll(known_mask);
        }
      }
    }

    // Stage 1.5: Robot-seeded connected ground reference ground_z(x, y)
    // via BFS flood-fill + smooth gap interpolation across occluded tunnel
    // floors (max 8 cells = 0.40m from each side).
    std::fill(ground_valid_.begin(), ground_valid_.end(), 0);
    std::fill(ground_gap_dist_.begin(), ground_gap_dist_.end(), 255);
    bfs_queue_.clear();

    auto findLowestNearZ = [&](uint64_t mask, double ref_z, double max_dz,
                               double &out_z) -> bool {
      uint64_t m = mask;
      while (m != 0) {
        const int zi = __builtin_ctzll(m);
        m &= (m - 1);
        const double wz = z_world_lut_[static_cast<size_t>(zi)];
        if (std::abs(wz - ref_z) <= max_dz) {
          out_z = wz;
          return true;
        }
      }
      return false;
    };

    const int rix = std::clamp(
        static_cast<int>(std::floor(r_x * inv_resolution_)) - origin_gx_, 0,
        nx_ - 1);
    const int riy = std::clamp(
        static_cast<int>(std::floor(r_y * inv_resolution_)) - origin_gy_, 0,
        ny_ - 1);

    constexpr int kSeedRadius = 13; // 0.65m around robot footprint
    for (int dx = -kSeedRadius; dx <= kSeedRadius; ++dx) {
      const int ix = rix + dx;
      if (ix < 0 || ix >= nx_) {
        continue;
      }
      for (int dy = -kSeedRadius; dy <= kSeedRadius; ++dy) {
        if (dx * dx + dy * dy > kSeedRadius * kSeedRadius) {
          continue;
        }
        const int iy = riy + dy;
        if (iy < 0 || iy >= ny_) {
          continue;
        }
        const size_t idx =
            static_cast<size_t>(ix) * ny_sz + static_cast<size_t>(iy);
        if (!cols_[idx].valid) {
          continue;
        }
        double z_cand = 0.0;
        if (findLowestNearZ(cols_[idx].occ_mask, r_z, 0.18, z_cand)) {
          ground_z_[idx] = z_cand;
          ground_valid_[idx] = 1;
          ground_gap_dist_[idx] = 0;
          bfs_queue_.push_back(static_cast<int>(idx));
        }
      }
    }
    const size_t r_idx =
        static_cast<size_t>(rix) * ny_sz + static_cast<size_t>(riy);
    if (!ground_valid_[r_idx]) {
      ground_z_[r_idx] = r_z;
      ground_valid_[r_idx] = 1;
      ground_gap_dist_[r_idx] = 0;
      bfs_queue_.push_back(static_cast<int>(r_idx));
    }

    auto hasFreeSpaceBelow = [&](int nix, int niy, double z_lo_check,
                                 double z_hi_check, float col_hit_t) -> bool {
      const int gx_n = origin_gx_ + nix;
      const int gy_n = origin_gy_ + niy;
      const size_t base_idx =
          (static_cast<size_t>(wrapCoord(gx_n, nx_)) * ny_sz +
           static_cast<size_t>(wrapCoord(gy_n, ny_))) *
          nz_sz;
      const int zi_lo = std::max(
          0, static_cast<int>(std::floor(z_lo_check * inv_resolution_)) -
                 origin_gz_);
      const int zi_hi = std::min(
          nz_ - 1, static_cast<int>(std::floor(z_hi_check * inv_resolution_)) -
                       origin_gz_);
      const float min_miss_t = col_hit_t - 1.0f;
      for (int zi = zi_lo; zi <= zi_hi; ++zi) {
        const size_t vidx =
            base_idx + static_cast<size_t>(wz_lut_[static_cast<size_t>(zi)]);
        if (log_odds_[vidx] < 0 && last_miss_time_[vidx] >= min_miss_t) {
          return true;
        }
      }
      return false;
    };

    // Phase A: BFS across real connected ground cells
    size_t q_head = 0;
    while (q_head < bfs_queue_.size()) {
      const int cur = bfs_queue_[q_head++];
      const int cx = cur / ny_;
      const int cy = cur % ny_;
      const double gz_cur = ground_z_[static_cast<size_t>(cur)];

      for (int dx = -1; dx <= 1; ++dx) {
        const int nix = cx + dx;
        if (nix < 0 || nix >= nx_) {
          continue;
        }
        const size_t nrow = static_cast<size_t>(nix) * ny_sz;
        for (int dy = -1; dy <= 1; ++dy) {
          if (dx == 0 && dy == 0) {
            continue;
          }
          const int niy = cy + dy;
          if (niy < 0 || niy >= ny_) {
            continue;
          }
          const size_t nidx = nrow + static_cast<size_t>(niy);
          if (ground_valid_[nidx] || !cols_[nidx].valid) {
            continue;
          }
          double z_cand = 0.0;
          if (findLowestNearZ(cols_[nidx].occ_mask, gz_cur, step_height_thresh_,
                              z_cand)) {
            // Prevent BFS from climbing from a ramp crest onto a floating
            // tunnel beam that has raycast free space underneath it.
            if (z_cand >= gz_cur + 0.10 &&
                hasFreeSpaceBelow(nix, niy, gz_cur - 0.05, z_cand - resolution_,
                                  cols_[nidx].col_last_hit_time)) {
              continue;
            }
            ground_z_[nidx] = z_cand;
            ground_valid_[nidx] = 1;
            ground_gap_dist_[nidx] = 0;
            bfs_queue_.push_back(static_cast<int>(nidx));
          }
        }
      }
    }

    // Phase A2: Independent seeding for disconnected flat lower floors
    // (e.g., tunnel floor below a ramp when robot is on the ramp at higher
    // r_z), so Phase B interpolates lower-tunnel ground from the lower floor
    // rather than dragging upper-ramp r_z over the lower tunnel.
    const size_t a2_start = bfs_queue_.size();
    for (int ix = 1; ix + 1 < nx_; ++ix) {
      const size_t row_off = static_cast<size_t>(ix) * ny_sz;
      for (int iy = 1; iy + 1 < ny_; ++iy) {
        const size_t idx = row_off + static_cast<size_t>(iy);
        if (ground_valid_[idx] || !cols_[idx].valid) {
          continue;
        }
        const double z0 = cols_[idx].z_low;
        if (z0 < r_z - 0.70 || z0 > r_z - 0.12) {
          continue;
        }
        int flat_nbrs = 0;
        for (int dx = -1; dx <= 1; ++dx) {
          const size_t nrow = static_cast<size_t>(ix + dx) * ny_sz;
          for (int dy = -1; dy <= 1; ++dy) {
            if (dx == 0 && dy == 0) {
              continue;
            }
            const size_t nidx = nrow + static_cast<size_t>(iy + dy);
            if (cols_[nidx].valid && std::abs(cols_[nidx].z_low - z0) <= 0.04) {
              flat_nbrs++;
            }
          }
        }
        if (flat_nbrs >= 3 &&
            !hasFreeSpaceBelow(ix, iy, z0 - 0.35, z0 - resolution_,
                               cols_[idx].col_last_hit_time)) {
          ground_z_[idx] = z0;
          ground_valid_[idx] = 1;
          ground_gap_dist_[idx] = 0;
          bfs_queue_.push_back(static_cast<int>(idx));
        }
      }
    }
    q_head = a2_start;
    while (q_head < bfs_queue_.size()) {
      const int cur = bfs_queue_[q_head++];
      const int cx = cur / ny_;
      const int cy = cur % ny_;
      const double gz_cur = ground_z_[static_cast<size_t>(cur)];
      for (int dx = -1; dx <= 1; ++dx) {
        const int nix = cx + dx;
        if (nix < 0 || nix >= nx_) {
          continue;
        }
        const size_t nrow = static_cast<size_t>(nix) * ny_sz;
        for (int dy = -1; dy <= 1; ++dy) {
          if (dx == 0 && dy == 0) {
            continue;
          }
          const int niy = cy + dy;
          if (niy < 0 || niy >= ny_) {
            continue;
          }
          const size_t nidx = nrow + static_cast<size_t>(niy);
          if (ground_valid_[nidx] || !cols_[nidx].valid) {
            continue;
          }
          double z_cand = 0.0;
          if (findLowestNearZ(cols_[nidx].occ_mask, gz_cur, step_height_thresh_,
                              z_cand)) {
            if (z_cand >= gz_cur + 0.10 &&
                hasFreeSpaceBelow(nix, niy, gz_cur - 0.05, z_cand - resolution_,
                                  cols_[nidx].col_last_hit_time)) {
              continue;
            }
            ground_z_[nidx] = z_cand;
            ground_valid_[nidx] = 1;
            ground_gap_dist_[nidx] = 0;
            bfs_queue_.push_back(static_cast<int>(nidx));
          }
        }
      }
    }

    // Phase B: Smooth gap interpolation across occluded tunnel floors / scan
    // gaps (up to 24 cells = 1.20m per side = 2.40m occluded span when column
    // is empty or overhead-only so ground_z_ carries continuously across the
    // 12x12m window under far tunnel entrances; 10 cells otherwise).
    constexpr uint8_t kMaxGapCellsNormal = 10;
    constexpr uint8_t kMaxGapCellsTunnel = 40;
    q_head = 0;
    while (q_head < bfs_queue_.size()) {
      const int cur = bfs_queue_[q_head++];
      const uint8_t cur_gap = ground_gap_dist_[static_cast<size_t>(cur)];
      if (cur_gap >= kMaxGapCellsTunnel) {
        continue;
      }
      const int cx = cur / ny_;
      const int cy = cur % ny_;
      const double gz_cur = ground_z_[static_cast<size_t>(cur)];

      for (int dx = -1; dx <= 1; ++dx) {
        const int nix = cx + dx;
        if (nix < 0 || nix >= nx_) {
          continue;
        }
        const size_t nrow = static_cast<size_t>(nix) * ny_sz;
        for (int dy = -1; dy <= 1; ++dy) {
          if (dx == 0 && dy == 0) {
            continue;
          }
          const int niy = cy + dy;
          if (niy < 0 || niy >= ny_) {
            continue;
          }
          const size_t nidx = nrow + static_cast<size_t>(niy);
          if (ground_valid_[nidx]) {
            continue;
          }
          const bool unobstructed_tunnel_gap =
              (!cols_[nidx].valid ||
               cols_[nidx].z_low >= gz_cur + robot_height_);
          const uint8_t max_gap =
              unobstructed_tunnel_gap ? kMaxGapCellsTunnel : kMaxGapCellsNormal;
          if (cur_gap >= max_gap) {
            continue;
          }
          double z_cand = 0.0;
          const bool valid_ground_reanchor =
              cols_[nidx].valid &&
              findLowestNearZ(cols_[nidx].occ_mask, gz_cur, 0.14, z_cand) &&
              !(z_cand >= gz_cur + 0.10 &&
                hasFreeSpaceBelow(nix, niy, gz_cur - 0.05, z_cand - resolution_,
                                  cols_[nidx].col_last_hit_time));
          if (valid_ground_reanchor) {
            ground_z_[nidx] = z_cand;
            ground_valid_[nidx] = 1;
            ground_gap_dist_[nidx] = 0;
            bfs_queue_.push_back(static_cast<int>(nidx));
          } else {
            // Smoothly average already-valid neighbor ground_z values
            double sum_gz = 0.0;
            int cnt_gz = 0;
            for (int gx_d = -1; gx_d <= 1; ++gx_d) {
              const int ax = nix + gx_d;
              if (ax < 0 || ax >= nx_) {
                continue;
              }
              for (int gy_d = -1; gy_d <= 1; ++gy_d) {
                const int ay = niy + gy_d;
                if (ay < 0 || ay >= ny_) {
                  continue;
                }
                const size_t aidx =
                    static_cast<size_t>(ax) * ny_sz + static_cast<size_t>(ay);
                if (ground_valid_[aidx]) {
                  sum_gz += ground_z_[aidx];
                  cnt_gz++;
                }
              }
            }
            ground_z_[nidx] = (cnt_gz > 0) ? (sum_gz / cnt_gz) : gz_cur;
            ground_valid_[nidx] = 1;
            ground_gap_dist_[nidx] = static_cast<uint8_t>(cur_gap + 1);
            bfs_queue_.push_back(static_cast<int>(nidx));
          }
        }
      }
    }

    // Stage 1.6: Edge-preserving 3x3 smoothing of ground_z_ -> ground_z_smooth_
    // Removes 0.05m Z-voxel quantization staircases on ramps while preserving
    // sharp step/cliff discontinuities (|dz| <= step_height_thresh_).
    for (int ix = 0; ix < nx_; ++ix) {
      const size_t row_off = static_cast<size_t>(ix) * ny_sz;
      for (int iy = 0; iy < ny_; ++iy) {
        const size_t idx = row_off + static_cast<size_t>(iy);
        if (!ground_valid_[idx]) {
          ground_z_smooth_[idx] = 0.0;
          continue;
        }
        const double gz0 = ground_z_[idx];
        double sum_g = gz0;
        int cnt_g = 1;
        for (int dx = -1; dx <= 1; ++dx) {
          const int nix = ix + dx;
          if (nix < 0 || nix >= nx_) {
            continue;
          }
          const size_t nrow = static_cast<size_t>(nix) * ny_sz;
          for (int dy = -1; dy <= 1; ++dy) {
            if (dx == 0 && dy == 0) {
              continue;
            }
            const int niy = iy + dy;
            if (niy < 0 || niy >= ny_) {
              continue;
            }
            const size_t nidx = nrow + static_cast<size_t>(niy);
            if (ground_valid_[nidx] &&
                std::abs(ground_z_[nidx] - gz0) <= step_height_thresh_) {
              sum_g += ground_z_[nidx];
              cnt_g++;
            }
          }
        }
        ground_z_smooth_[idx] = sum_g / static_cast<double>(cnt_g);
      }
    }

    // Stage 2: Clean column classification against local ground-plane normal
    // (h_perp = (wz - ground_z_smooth_) * n_z).
    const double eff_min_clearance = min_clearance_;
    const double terrain_max_r_sq =
        terrain_analysis_max_range_ * terrain_analysis_max_range_;
    for (int ix = 0; ix < nx_; ++ix) {
      const int gx = origin_gx_ + ix;
      const int wx_idx = wrapCoord(gx, nx_);
      const size_t row_off = static_cast<size_t>(ix) * ny_sz;
      for (int iy = 0; iy < ny_; ++iy) {
        const size_t idx = row_off + static_cast<size_t>(iy);
        ColInfo &ci = cols_[idx];
        if (!ci.valid) {
          continue;
        }

        const bool has_gref = (ground_valid_[idx] != 0);
        double gz = has_gref ? ground_z_smooth_[idx]
                             : ((ci.z_low >= r_z + robot_height_)
                                    ? r_z
                                    : std::min(ci.z_low, r_z));
        double plane_nz = 1.0;
        if (has_gref) {
          // Fast central-difference local ground-plane normal on
          // ground_z_smooth_ so 14-18 deg ramps project along their true
          // tangent plane instead of world Z.
          double gx_s = 0.0;
          double gy_s = 0.0;
          if (ix >= 2 && ix + 2 < nx_) {
            const size_t xp =
                static_cast<size_t>(ix + 2) * ny_sz + static_cast<size_t>(iy);
            const size_t xm =
                static_cast<size_t>(ix - 2) * ny_sz + static_cast<size_t>(iy);
            if (ground_valid_[xp] && ground_valid_[xm] &&
                std::abs(ground_z_smooth_[xp] - gz) <=
                    step_height_thresh_ * 1.5 &&
                std::abs(ground_z_smooth_[xm] - gz) <=
                    step_height_thresh_ * 1.5) {
              gx_s = (ground_z_smooth_[xp] - ground_z_smooth_[xm]) /
                     (4.0 * resolution_);
            }
          }
          if (iy >= 2 && iy + 2 < ny_) {
            const size_t yp = row_off + static_cast<size_t>(iy + 2);
            const size_t ym = row_off + static_cast<size_t>(iy - 2);
            if (ground_valid_[yp] && ground_valid_[ym] &&
                std::abs(ground_z_smooth_[yp] - gz) <=
                    step_height_thresh_ * 1.5 &&
                std::abs(ground_z_smooth_[ym] - gz) <=
                    step_height_thresh_ * 1.5) {
              gy_s = (ground_z_smooth_[yp] - ground_z_smooth_[ym]) /
                     (4.0 * resolution_);
            }
          }
          const double g_tan_sq = gx_s * gx_s + gy_s * gy_s;
          if (g_tan_sq > 0.0 &&
              g_tan_sq < 0.25) { // <= ~26 deg valid ramp slope
            plane_nz = 1.0 / std::sqrt(1.0 + g_tan_sq);
          }
        }

        uint64_t m = ci.occ_mask;
        bool found_surf = false;
        bool found_body = false;
        bool found_low_body = false;
        bool found_overhead = false;
        bool found_high_ceiling = false;
        double z_high_ceiling = 0.0;

        while (m != 0) {
          const int zi = __builtin_ctzll(m);
          m &= (m - 1);
          const double wz = z_world_lut_[static_cast<size_t>(zi)];
          const double h_rel = (wz - gz) * plane_nz;

          if (h_rel >= -0.15 && h_rel < eff_min_clearance) {
            if (!found_surf) {
              ci.z_surf = wz;
              found_surf = true;
            }
          } else if (h_rel >= eff_min_clearance && h_rel < robot_height_) {
            if (!found_body) {
              ci.first_body_pt = Eigen::Vector3d(ci.wx, ci.wy, wz);
              found_body = true;
            }
            if (h_rel < robot_height_ - 0.035) {
              found_low_body = true;
            }
          } else if (h_rel >= robot_height_ && h_rel <= overhead_max_height_) {
            if (!found_overhead) {
              ci.first_overhead_pt = Eigen::Vector3d(ci.wx, ci.wy, wz);
              found_overhead = true;
            }
          } else if (h_rel > overhead_max_height_) {
            if (!found_high_ceiling) {
              z_high_ceiling = wz;
              found_high_ceiling = true;
            }
          }
        }

        ci.has_surface = found_surf;
        ci.has_lower_body_obs = found_body;
        ci.has_body_obs = found_body;

        const int gy_col = origin_gy_ + iy;
        const int wy_idx = wrapCoord(gy_col, ny_);
        const size_t r_cidx =
            static_cast<size_t>(wx_idx) * ny_sz + static_cast<size_t>(wy_idx);
        const float mem_age = cur_time_rel - mem_last_seen_t_[r_cidx];
        const bool mem_valid =
            (mem_sem_[r_cidx] != 0 && mem_age >= 0.0f &&
             mem_age <= static_cast<float>(semantic_memory_ttl_));

        auto countFreeInCol = [&](int c_ix, int c_iy, double top_z,
                                  float min_miss_t, int cap) -> int {
          const int c_wx = wrapCoord(origin_gx_ + c_ix, nx_);
          const int c_wy = wrapCoord(origin_gy_ + c_iy, ny_);
          const size_t b_idx =
              (static_cast<size_t>(c_wx) * ny_sz + static_cast<size_t>(c_wy)) *
              nz_sz;
          const int zi_lo = std::max(
              0, static_cast<int>(std::floor((gz + 0.05) * inv_resolution_)) -
                     origin_gz_);
          const int zi_hi = std::min(
              nz_ - 1, static_cast<int>(std::floor(
                           std::min(top_z - resolution_, gz + robot_height_) *
                           inv_resolution_)) -
                           origin_gz_);
          int cnt = 0;
          for (int zi = zi_lo; zi <= zi_hi; ++zi) {
            const size_t vidx =
                b_idx + static_cast<size_t>(wz_lut_[static_cast<size_t>(zi)]);
            if (log_odds_[vidx] < 0 && last_miss_time_[vidx] >= min_miss_t) {
              cnt++;
              if (cnt >= cap) {
                break;
              }
            }
          }
          return cnt;
        };

        if (!enable_column_projection_) {
        if (found_body) {
          if (mem_valid && mem_sem_[r_cidx] == 2 && !found_low_body &&
              found_overhead) {
            // Sticky OVERHEAD memory: ignore single grazing voxel near
            // robot_height_ (e.g. ramp quantization) unless a genuine
            // obstacle blocks underneath the beam (h_rel < robot_height_
            // - 3.5cm).
            ci.has_lower_body_obs = false;
            ci.has_body_obs = false;
            ci.has_overhead = true;
            mem_last_seen_t_[r_cidx] = cur_time_rel;
          } else {
            // Grounded obstacle/wall confirmed in body band -> refresh WALL
            // memory
            mem_sem_[r_cidx] = 1;
            mem_last_seen_t_[r_cidx] = cur_time_rel;
          }
        } else if (found_overhead) {
          const int free_self =
              has_gref ? countFreeInCol(ix, iy, ci.first_overhead_pt.z(),
                                        ci.col_last_hit_time - 1.5f, 2)
                       : 0;
          if (mem_valid && mem_sem_[r_cidx] == 1 && free_self == 0) {
            // Human-eye WALL memory: solid wall whose body band had a 32-line
            // ring gap or decayed faster than ground, with zero ray
            // penetration underneath -> keep as BODY_OBSTACLE (never blue).
            ci.has_body_obs = true;
            ci.first_body_pt = ci.first_overhead_pt;
          } else if (found_surf) {
            // Ground-backed TUNNEL_OVERHEAD candidate (Stage 2.02 will still
            // guard against 32-line ring gaps adjacent to vertical walls).
            ci.has_overhead = true;
            ci.ground_backed_overhead = true;
            if (free_self >= 1) {
              mem_sem_[r_cidx] = 2;
              mem_last_seen_t_[r_cidx] = cur_time_rel;
            }
          } else if (has_gref) {
            if (mem_valid && mem_sem_[r_cidx] == 2) {
              // Human-eye OVERHEAD memory: previously verified tunnel beam
              // remains TUNNEL_OVERHEAD even when floor is occluded at range.
              ci.has_overhead = true;
              mem_last_seen_t_[r_cidx] = cur_time_rel;
            } else {
              // Check single-column free space OR 3x3 neighborhood free volume
              int free_3x3 = free_self;
              if (free_self == 0) {
                for (int dx = -1; dx <= 1 && free_3x3 < 2; ++dx) {
                  const int nix = ix + dx;
                  if (nix < 0 || nix >= nx_) {
                    continue;
                  }
                  for (int dy = -1; dy <= 1 && free_3x3 < 2; ++dy) {
                    if (dx == 0 && dy == 0) {
                      continue;
                    }
                    const int niy = iy + dy;
                    if (niy < 0 || niy >= ny_) {
                      continue;
                    }
                    free_3x3 += countFreeInCol(
                        nix, niy, ci.first_overhead_pt.z(),
                        ci.col_last_hit_time - 2.0f, 2 - free_3x3);
                  }
                }
              }
              if (free_self >= 1 || free_3x3 >= 2) {
                ci.has_overhead = true;
                mem_sem_[r_cidx] = 2;
                mem_last_seen_t_[r_cidx] = cur_time_rel;
              } else {
                // Provisional floating obstacle (Stage 2.05 / 2.1 may upgrade)
                ci.has_body_obs = true;
                ci.first_body_pt = ci.first_overhead_pt;
              }
            }
          }
        } else if (!found_surf && found_high_ceiling) {
          // High ceiling (> overhead_max_height_): never SURFACE or
          // BODY_OBSTACLE
          if (mem_valid && mem_sem_[r_cidx] == 1 &&
              countFreeInCol(ix, iy, z_high_ceiling,
                             ci.col_last_hit_time - 1.5f, 1) == 0) {
            ci.has_body_obs = true;
            ci.first_body_pt = Eigen::Vector3d(ci.wx, ci.wy, z_high_ceiling);
          } else if (has_gref && (z_high_ceiling - gz) >= robot_height_) {
            ci.has_overhead = true;
            ci.first_overhead_pt =
                Eigen::Vector3d(ci.wx, ci.wy, z_high_ceiling);
          }
        } else if (found_surf) {
          // Bare surface with no elevated obstacle/overhead -> clear memory
          mem_sem_[r_cidx] = 0;
        }
        }  // end legacy memory classification (new mode uses column projection)
      }
    }

    // Stage 2.01: Column-level 2D passability projection.  This is the
    // ROG-Map/USTC-style alternative to trusting a single free ray: compute
    // each column's vertical structure once, then decide ground / wall /
    // hollow overhead.  The 3D voxels are kept unchanged; only the 2D semantic
    // flags are rewritten, so DO NOT erase a tunnel/beam here.
    if (enable_column_projection_) {
      const int gap_cells = std::max(
          0, static_cast<int>(std::lround(column_gap_fill_ * inv_resolution_)));
      for (int ix = 0; ix < nx_; ++ix) {
        const int gx = origin_gx_ + ix;
        const int wx_idx = wrapCoord(gx, nx_);
        const size_t row_off = static_cast<size_t>(ix) * ny_sz;
        for (int iy = 0; iy < ny_; ++iy) {
          const size_t idx = row_off + static_cast<size_t>(iy);
          ColInfo &ci = cols_[idx];
          if (!ci.valid || ci.occ_mask == 0) {
            continue;
          }
          if (ci.known_count < column_min_observed_) {
            // Not enough observed structure: leave the legacy decision for
            // this column rather than inventing a wall/tunnel.
            continue;
          }

          const bool has_gref = (ground_valid_[idx] != 0);
          const double gz =
              has_gref ? ground_z_smooth_[idx]
                       : ((ci.z_low >= r_z + robot_height_)
                              ? r_z
                              : std::min(ci.z_low, r_z));
          const uint64_t closed =
              closeVerticalMask(ci.occ_mask, nz_, gap_cells);
          if (closed == 0) {
            continue;
          }
          const int first_zi = __builtin_ctzll(closed);
          const int last_zi = 63 - __builtin_clzll(closed);
          const double z_low = z_world_lut_[static_cast<size_t>(first_zi)];
          const double z_high = z_world_lut_[static_cast<size_t>(last_zi)];
          const int occ_count = __builtin_popcountll(closed);
          const double height_delta = z_high - z_low;
          const double vertical_ratio =
              height_delta > 1e-6
                  ? (std::max(0, occ_count - 1) * resolution_) / height_delta
                  : 0.0;

          int max_hole_cells = 0;
          {
            int run = 0;
            for (int zi = first_zi + 1; zi < last_zi; ++zi) {
              if ((closed & (uint64_t{1} << zi)) != 0) {
                run = 0;
              } else if (++run > max_hole_cells) {
                max_hole_cells = run;
              }
            }
          }
          const double max_hole = max_hole_cells * resolution_;

          const double band_lo = gz + min_clearance_;
          const double band_hi = gz + robot_height_;
          int robot_band_occ = 0;
          int robot_band_known = 0;
          bool surface_here = false;
          double z_surf_new = 0.0;
          bool have_body = false;
          bool have_overhead = false;
          double first_body_z = gz;
          double first_overhead_z = z_high;
          for (int zi = first_zi; zi <= last_zi; ++zi) {
            const double wz = z_world_lut_[static_cast<size_t>(zi)];
            const bool occ = (closed & (uint64_t{1} << zi)) != 0;
            const bool known = (ci.known_mask & (uint64_t{1} << zi)) != 0;
            if (known && wz >= band_lo && wz < band_hi) {
              robot_band_known++;
            }
            if (!occ) {
              continue;
            }
            if (!surface_here && wz >= gz - 0.15 && wz < band_lo) {
              surface_here = true;
              z_surf_new = wz;
            }
            if (wz >= band_lo && wz < band_hi) {
              robot_band_occ++;
              if (!have_body) {
                first_body_z = wz;
                have_body = true;
              }
            } else if (wz >= band_hi) {
              if (!have_overhead) {
                first_overhead_z = wz;
                have_overhead = true;
              }
            }
          }

          const bool above_robot = (z_high > band_hi + 1e-6);
          // A solid vertical structure that extends through the robot height
          // band is a wall, even if one 32-line ring left a gap in that band
          // (small gaps were already closed).  A hollow tunnel has a large
          // vertical hole and a low occupancy ratio instead.
          const bool solid_vertical =
              (height_delta >= column_wall_height_delta_min_) &&
              (vertical_ratio >= column_wall_occupancy_ratio_min_) &&
              (max_hole < robot_height_);
          const bool hollow =
              (height_delta >= robot_height_) &&
              (max_hole >= robot_height_) &&
              (vertical_ratio <= column_tunnel_occupancy_ratio_max_) &&
              !solid_vertical;

          // A solid vertical column is a wall even when its lower/robot-band
          // part was not observed in this frame (the upper wall segment must
          // not be mistaken for a passable overhead beam).
          bool body = (robot_band_occ > 0) || (solid_vertical && !hollow);
          if (!body && surface_here && above_robot && !hollow) {
            // Ground plus a structure above, but no hollow gap and no vertical
            // band hit: conservative wall decision (sparse 32-line wall).
            body = true;
          }
          const bool overhead = !body && above_robot;
          const bool surface = !body && !overhead && surface_here;

          // Short semantic hysteresis (Walker-style ~1.5 s) for structures that
          // flicker between wall and overhead when a sparse ring loses the
          // robot-band or a slit: keep the previous wall decision briefly.  The
          // old 25 s memory / free-ray guards are intentionally bypassed.
          const int wy_idx_h = wrapCoord(origin_gy_ + iy, ny_);
          const size_t r_cidx_h = static_cast<size_t>(wx_idx) * ny_sz +
                                  static_cast<size_t>(wy_idx_h);
          const int prev_sem = mem_sem_[r_cidx_h];
          const float prev_age = cur_time_rel - mem_last_seen_t_[r_cidx_h];
          const bool prev_wall =
              (prev_sem == 1 && prev_age >= 0.0f &&
               prev_age <= static_cast<float>(column_semantic_hold_));
          const bool prev_overhead =
              (prev_sem == 2 && prev_age >= 0.0f &&
               prev_age <= static_cast<float>(column_semantic_hold_));
          bool body_out = body;
          bool overhead_out = overhead;
          if (!body_out && prev_wall) {
            body_out = true;
          }
          if (!body_out && prev_overhead) {
            overhead_out = true;
          }
          if (body_out) {
            overhead_out = false;
          }
          // Only refresh the memory timestamp on current-frame evidence.  A
          // held wall/overhead must NOT refresh itself (otherwise a single
          // wall decision would become a permanent 25 s-like memory).
          if (body) {
            mem_sem_[r_cidx_h] = 1;
            mem_last_seen_t_[r_cidx_h] = cur_time_rel;
          } else if (overhead) {
            if (!prev_wall) {
              mem_sem_[r_cidx_h] = 2;
              mem_last_seen_t_[r_cidx_h] = cur_time_rel;
            }
          } else if (!prev_wall && !prev_overhead) {
            mem_sem_[r_cidx_h] = 0;
          }

          ci.occ_count = occ_count;
          ci.z_high = z_high;
          ci.height_delta = height_delta;
          ci.vertical_occ_ratio = vertical_ratio;
          ci.max_hole = max_hole;
          ci.robot_band_occ = robot_band_occ;
          ci.robot_band_known = robot_band_known;
          ci.has_surface = surface_here;
          if (surface_here) {
            ci.z_surf = z_surf_new;
          }
          ci.has_body_obs = body_out;
          ci.has_lower_body_obs = body_out;
          ci.has_upper_body_only = false;
          ci.has_overhead = overhead_out;
          ci.ground_backed_overhead = overhead_out && surface_here;
          if (body_out) {
            ci.first_body_pt = Eigen::Vector3d(ci.wx, ci.wy, first_body_z);
          }
          if (overhead_out) {
            ci.first_overhead_pt =
                Eigen::Vector3d(ci.wx, ci.wy, first_overhead_z);
          }
          (void)surface;
        }
      }
    }

    if (!enable_column_projection_) {
    // Stage 2.02: Multi-pass 3x3 Wall-Continuity Guard (USTC vertical-wall
    // continuity). Prevents 32-line ring gaps or Mid-360 sparse frames from
    // turning a vertical wall into blue TUNNEL_OVERHEAD when rays never
    // penetrate underneath (!has_free_under).
    for (int w_pass = 0; w_pass < 8; ++w_pass) {
      bool changed = false;
      for (int ix = 0; ix < nx_; ++ix) {
        const int wx_idx = wrapCoord(origin_gx_ + ix, nx_);
        const size_t row_off = static_cast<size_t>(ix) * ny_sz;
        for (int iy = 0; iy < ny_; ++iy) {
          const size_t idx = row_off + static_cast<size_t>(iy);
          ColInfo &ci = cols_[idx];
          const size_t idx_c = row_off + static_cast<size_t>(iy);
          if (!ci.valid || !ci.has_overhead || ci.has_lower_body_obs) {
            continue;
          }
          // Do not let Stage 2.02 overwrite an already-remembered OVERHEAD beam
          const int wy_idx_g = wrapCoord(origin_gy_ + iy, ny_);
          const size_t r_cidx_g = static_cast<size_t>(wx_idx) * ny_sz +
                                  static_cast<size_t>(wy_idx_g);
          if (mem_sem_[r_cidx_g] == 2 &&
              (cur_time_rel - mem_last_seen_t_[r_cidx_g]) <=
                  static_cast<float>(semantic_memory_ttl_)) {
            continue;
          }
          (void)idx_c;
          double z_col_max = ci.z_low;
          uint64_t m_max = ci.occ_mask;
          if (m_max != 0) {
            const int zi_top = 63 - __builtin_clzll(m_max);
            if (zi_top >= 0 && zi_top < nz_) {
              z_col_max = z_world_lut_[static_cast<size_t>(zi_top)];
            }
          }
          const double gz = ground_valid_[idx] ? ground_z_smooth_[idx] : r_z;
          const bool tall_wall_col = (z_col_max - gz >= 0.45);
          if (ci.first_overhead_pt.z() - gz >=
              robot_height_ + (tall_wall_col ? 0.55 : 0.18)) {
            continue;
          }
          // Protect real tunnels: if rays penetrated below this column, keep OV
          const int c_wx = wrapCoord(origin_gx_ + ix, nx_);
          const int c_wy = wrapCoord(origin_gy_ + iy, ny_);
          const size_t b_idx =
              (static_cast<size_t>(c_wx) * ny_sz + static_cast<size_t>(c_wy)) *
              nz_sz;
          const int zi_lo = std::max(
              0, static_cast<int>(std::floor((gz + 0.05) * inv_resolution_)) -
                     origin_gz_);
          const int zi_hi = std::min(
              nz_ - 1, static_cast<int>(std::floor(
                           std::min(ci.first_overhead_pt.z() - resolution_,
                                    gz + robot_height_) *
                           inv_resolution_)) -
                           origin_gz_);
          bool has_free_under = false;
          const float min_miss_t = ci.col_last_hit_time - 1.5f;
          for (int zi = zi_lo; zi <= zi_hi; ++zi) {
            const size_t vidx =
                b_idx + static_cast<size_t>(wz_lut_[static_cast<size_t>(zi)]);
            if (log_odds_[vidx] < 0 && last_miss_time_[vidx] >= min_miss_t) {
              has_free_under = true;
              break;
            }
          }
          if (has_free_under) {
            continue;
          }
          bool has_grounded_wall_nbr = false;
          for (int dx = -1; dx <= 1 && !has_grounded_wall_nbr; ++dx) {
            const int nix = ix + dx;
            if (nix < 0 || nix >= nx_) {
              continue;
            }
            for (int dy = -1; dy <= 1; ++dy) {
              if (dx == 0 && dy == 0) {
                continue;
              }
              const int niy = iy + dy;
              if (niy < 0 || niy >= ny_) {
                continue;
              }
              const size_t nidx =
                  static_cast<size_t>(nix) * ny_sz + static_cast<size_t>(niy);
              if (cols_[nidx].has_lower_body_obs ||
                  (cols_[nidx].has_body_obs &&
                   cols_[nidx].ground_backed_overhead == false &&
                   !cols_[nidx].has_overhead && ground_valid_[nidx] &&
                   (cols_[nidx].first_body_pt.z() - ground_z_smooth_[nidx]) <
                       robot_height_ + 0.55)) {
                has_grounded_wall_nbr = true;
                break;
              }
            }
          }
          if (has_grounded_wall_nbr) {
            ci.has_overhead = false;
            ci.ground_backed_overhead = false;
            ci.has_body_obs = true;
            ci.first_body_pt = ci.first_overhead_pt;
            const int wy_idx = wrapCoord(origin_gy_ + iy, ny_);
            const size_t r_cidx = static_cast<size_t>(wx_idx) * ny_sz +
                                  static_cast<size_t>(wy_idx);
            mem_sem_[r_cidx] = 1;
            mem_last_seen_t_[r_cidx] = cur_time_rel;
            changed = true;
          }
        }
      }
      if (!changed) {
        break;
      }
    }

    // Stage 2.05: Floating Overhead Component Topology.
    // A distant tunnel beam (>= 4 cells) floats above smooth interpolated
    // ground with zero body-band hits along its front span and only touches
    // grounded pillars at its ends (<= 25% grounded-body adjacency).
    std::fill(float_visited_.begin(), float_visited_.end(), 0);
    for (int ix = 0; ix < nx_; ++ix) {
      const size_t row_off = static_cast<size_t>(ix) * ny_sz;
      for (int iy = 0; iy < ny_; ++iy) {
        const size_t seed = row_off + static_cast<size_t>(iy);
        if (float_visited_[seed]) {
          continue;
        }
        const ColInfo &sci = cols_[seed];
        if (!sci.valid || !sci.has_body_obs || sci.has_lower_body_obs) {
          continue;
        }
        const double s_gz = ground_valid_[seed] ? ground_z_smooth_[seed] : r_z;
        if ((sci.first_body_pt.z() - s_gz) < robot_height_) {
          continue;
        }
        // Do not upgrade occluded upper outer walls whose lowest hit is > 0.85m
        // above ground (real tunnel beams start lower: ~0.25-0.75m above gz).
        if ((sci.first_body_pt.z() - s_gz) > 0.85) {
          continue;
        }

        float_comp_cells_.clear();
        float_visited_[seed] = 1;
        float_comp_cells_.push_back(static_cast<int>(seed));
        int grounded_adj_cells = 0;

        size_t head = 0;
        while (head < float_comp_cells_.size()) {
          const int cur = float_comp_cells_[head++];
          const int cx = cur / ny_;
          const int cy = cur % ny_;
          bool cell_touches_grounded = false;

          for (int dx = -1; dx <= 1; ++dx) {
            const int nix = cx + dx;
            if (nix < 0 || nix >= nx_) {
              continue;
            }
            for (int dy = -1; dy <= 1; ++dy) {
              if (dx == 0 && dy == 0) {
                continue;
              }
              const int niy = cy + dy;
              if (niy < 0 || niy >= ny_) {
                continue;
              }
              const size_t nidx =
                  static_cast<size_t>(nix) * ny_sz + static_cast<size_t>(niy);
              const ColInfo &nci = cols_[nidx];
              if (!nci.valid) {
                continue;
              }
              if (nci.has_lower_body_obs) {
                cell_touches_grounded = true;
              } else if (!float_visited_[nidx] && nci.has_body_obs) {
                const double n_gz =
                    ground_valid_[nidx] ? ground_z_smooth_[nidx] : r_z;
                if ((nci.first_body_pt.z() - n_gz) >= robot_height_ &&
                    std::abs(
                        nci.first_body_pt.z() -
                        cols_[static_cast<size_t>(cur)].first_body_pt.z()) <=
                        0.25) {
                  float_visited_[nidx] = 1;
                  float_comp_cells_.push_back(static_cast<int>(nidx));
                }
              }
            }
          }
          if (cell_touches_grounded) {
            grounded_adj_cells++;
          }
        }

        const int comp_sz = static_cast<int>(float_comp_cells_.size());
        if (comp_sz >= 3 && (grounded_adj_cells * 2 <= comp_sz ||
                             (comp_sz >= 4 && grounded_adj_cells <= 2))) {
          for (const int c_int : float_comp_cells_) {
            const size_t cidx_u = static_cast<size_t>(c_int);
            ColInfo &fci = cols_[cidx_u];
            fci.has_body_obs = false;
            fci.has_overhead = true;
            fci.first_overhead_pt = fci.first_body_pt;
            const int fx = c_int / ny_;
            const int fy = c_int % ny_;
            const size_t r_cidx =
                static_cast<size_t>(wrapCoord(origin_gx_ + fx, nx_)) * ny_sz +
                static_cast<size_t>(wrapCoord(origin_gy_ + fy, ny_));
            mem_sem_[r_cidx] = 2;
            mem_last_seen_t_[r_cidx] = cur_time_rel;
          }
        }
      }
    }

    // Stage 2.1: Safe 6-pass TUNNEL_OVERHEAD propagation into occluded-floor
    // beam columns ONLY when adjacent to verified overhead at matching Z AND
    // with zero body-band wall neighbors (never into real walls/boxes!).
    for (int pass = 0; pass < 6; ++pass) {
      for (int ix = 0; ix < nx_; ++ix) {
        const int wx_idx = wrapCoord(origin_gx_ + ix, nx_);
        const size_t row_off = static_cast<size_t>(ix) * ny_sz;
        for (int iy = 0; iy < ny_; ++iy) {
          const size_t idx = row_off + static_cast<size_t>(iy);
          ColInfo &ci = cols_[idx];
          if (!ci.valid || ci.has_surface || ci.has_overhead ||
              !ground_valid_[idx]) {
            continue;
          }
          // Must have ZERO occupied voxels in body band [gz+min_cl, gz+rob_h)
          const double gz = ground_z_smooth_[idx];
          if (ci.first_body_pt.z() - gz < robot_height_) {
            continue;
          }
          bool has_verified_ov_nbr = false;
          bool has_true_body_nbr = false;
          for (int dx = -1; dx <= 1; ++dx) {
            const int nix = ix + dx;
            if (nix < 0 || nix >= nx_) {
              continue;
            }
            for (int dy = -1; dy <= 1; ++dy) {
              if (dx == 0 && dy == 0) {
                continue;
              }
              const int niy = iy + dy;
              if (niy < 0 || niy >= ny_) {
                continue;
              }
              const size_t nidx =
                  static_cast<size_t>(nix) * ny_sz + static_cast<size_t>(niy);
              const ColInfo &nci = cols_[nidx];
              if (nci.has_body_obs && ground_valid_[nidx] &&
                  (nci.first_body_pt.z() - ground_z_smooth_[nidx]) <
                      robot_height_) {
                has_true_body_nbr = true;
              }
              if (nci.has_overhead && std::abs(nci.first_overhead_pt.z() -
                                               ci.first_body_pt.z()) <= 0.15) {
                has_verified_ov_nbr = true;
              }
            }
          }
          if (has_verified_ov_nbr && !has_true_body_nbr) {
            ci.has_body_obs = false;
            ci.has_overhead = true;
            ci.first_overhead_pt = ci.first_body_pt;
            const int wy_idx = wrapCoord(origin_gy_ + iy, ny_);
            const size_t r_cidx = static_cast<size_t>(wx_idx) * ny_sz +
                                  static_cast<size_t>(wy_idx);
            mem_sem_[r_cidx] = 2;
            mem_last_seen_t_[r_cidx] = cur_time_rel;
          }
        }
      }
    }

    }  // end legacy Stage 2.02/2.05/2.1 overhead guards

    // Stage 2.2: Morphological denoising of BODY_OBSTACLE (drop isolated
    // 0-neighbor specks when min_body_obs_neighbors_ == 1).
    for (size_t i = 0; i < total_cols; ++i) {
      raw_body_obs_[i] = cols_[i].has_body_obs ? 1 : 0;
    }
    for (int ix = 0; ix < nx_; ++ix) {
      const size_t row_off = static_cast<size_t>(ix) * ny_sz;
      for (int iy = 0; iy < ny_; ++iy) {
        const size_t idx = row_off + static_cast<size_t>(iy);
        if (!raw_body_obs_[idx]) {
          continue;
        }
        int nbr_obs = 0;
        for (int dx = -1; dx <= 1; ++dx) {
          const int nix = ix + dx;
          if (nix < 0 || nix >= nx_) {
            continue;
          }
          for (int dy = -1; dy <= 1; ++dy) {
            if (dx == 0 && dy == 0) {
              continue;
            }
            const int niy = iy + dy;
            if (niy < 0 || niy >= ny_) {
              continue;
            }
            if (raw_body_obs_[static_cast<size_t>(nix) * ny_sz +
                              static_cast<size_t>(niy)]) {
              nbr_obs++;
            }
          }
        }
        if (nbr_obs < min_body_obs_neighbors_) {
          cols_[idx].has_body_obs = false;
        }
      }
    }

    // Stage 2.5: Edge-preserving 3x3 smoothed surface height for slope/drop-off
    std::fill(z_smooth_valid_.begin(), z_smooth_valid_.end(), 0);
    for (int ix = 0; ix < nx_; ++ix) {
      const size_t row_off = static_cast<size_t>(ix) * ny_sz;
      for (int iy = 0; iy < ny_; ++iy) {
        const size_t idx = row_off + static_cast<size_t>(iy);
        const ColInfo &ci = cols_[idx];
        if (!ci.valid || !ci.has_surface || ci.has_body_obs) {
          continue;
        }
        const double z0 =
            ground_valid_[idx] ? ground_z_smooth_[idx] : ci.z_surf;
        double sum_z = 0.0;
        int cnt = 0;
        for (int dx = -1; dx <= 1; ++dx) {
          const int nix = ix + dx;
          if (nix < 0 || nix >= nx_) {
            continue;
          }
          for (int dy = -1; dy <= 1; ++dy) {
            const int niy = iy + dy;
            if (niy < 0 || niy >= ny_) {
              continue;
            }
            const size_t nidx =
                static_cast<size_t>(nix) * ny_sz + static_cast<size_t>(niy);
            const ColInfo &nci = cols_[nidx];
            if (nci.valid && nci.has_surface && !nci.has_body_obs) {
              const double nz_v =
                  ground_valid_[nidx] ? ground_z_smooth_[nidx] : nci.z_surf;
              if (std::abs(nz_v - z0) < step_height_thresh_) {
                sum_z += nz_v;
                cnt++;
              }
            }
          }
        }
        if (cnt >= 3) {
          z_smooth_[idx] = sum_z / static_cast<double>(cnt);
          z_smooth_valid_[idx] = 1;
        }
      }
    }

    // Stage 3: 8-direction cross-shadow drop-off lookahead + 7x7 outlier-
    // rejected plane-fit slope + unified self-robot filter.
    const double max_slope_tan = std::tan(max_slope_deg_ * M_PI / 180.0);
    const double self_r_sq = self_filter_radius_ * self_filter_radius_;
    static constexpr int kDirs[8][2] = {{1, 0}, {-1, 0}, {0, 1},  {0, -1},
                                        {1, 1}, {1, -1}, {-1, 1}, {-1, -1}};
    const int max_look_steps = std::max(
        2, static_cast<int>(std::ceil(drop_lookahead_dist_ * inv_resolution_)));

    std::fill(sem_grid_.begin(), sem_grid_.end(), SemanticType::UNKNOWN);

    for (int ix = 0; ix < nx_; ++ix) {
      const size_t row_off = static_cast<size_t>(ix) * ny_sz;
      for (int iy = 0; iy < ny_; ++iy) {
        const size_t c_idx = row_off + static_cast<size_t>(iy);
        const ColInfo &ci = cols_[c_idx];
        if (!ci.valid) {
          continue;
        }

        const double wx = ci.wx;
        const double wy = ci.wy;
        const double rdx = wx - r_x;
        const double rdy = wy - r_y;
        const double r_dist_sq = rdx * rdx + rdy * rdy;
        const bool inside_self = r_dist_sq < self_r_sq;
        const bool within_terrain_range = r_dist_sq <= terrain_max_r_sq;

        const bool has_surface = ci.has_surface;
        const bool has_body_obs = (!inside_self && ci.has_body_obs);
        const bool has_overhead = ci.has_overhead;

        bool is_dropoff = false;
        bool is_steep_or_step = false;

        if (!inside_self && within_terrain_range && has_surface &&
            !has_body_obs && z_smooth_valid_[c_idx]) {
          const double z_here = z_smooth_[c_idx];

          // 3a: 8-direction cross-shadow drop-off lookahead (0.40m, capped at
          // 2.8m range and requiring supported lower target so 1-voxel outliers
          // on fast turns never trigger false DROP_OFF spikes).
          constexpr double kDropOffMaxRangeSq = 2.8 * 2.8;
          if (r_dist_sq <= kDropOffMaxRangeSq) {
            int dropoff_dirs = 0;
            for (int d = 0; d < 8; ++d) {
              const int ddx = kDirs[d][0];
              const int ddy = kDirs[d][1];
              const double step_len = (ddx != 0 && ddy != 0)
                                          ? (resolution_ * 1.41421356)
                                          : resolution_;
              for (int k = 1; k <= max_look_steps; ++k) {
                const double dist = static_cast<double>(k) * step_len;
                if (dist > drop_lookahead_dist_) {
                  break;
                }
                const int nix = ix + k * ddx;
                const int niy = iy + k * ddy;
                if (nix < 0 || nix >= nx_ || niy < 0 || niy >= ny_) {
                  break;
                }
                const size_t n_idx =
                    static_cast<size_t>(nix) * ny_sz + static_cast<size_t>(niy);
                const ColInfo &nci = cols_[n_idx];
                if (!nci.valid) {
                  continue; // Cross empty/shadow cells
                }
                // A drop-off must be measured to the neighbor's *surface*, not
                // to its lowest occupied voxel.  The latter is the lower tunnel
                // floor under an overhead beam and produced cross-level DROP
                // false positives.  Require an actual observed surface.
                if (!nci.has_surface) {
                  if (nci.has_body_obs &&
                      nci.first_body_pt.z() > z_here + min_clearance_) {
                    break;
                  }
                  continue;
                }
                const double drop = z_here - nci.z_surf;
                if (drop >= max_drop_height_ &&
                    (drop / dist) >= drop_slope_tan_) {
                  // Verify lower target is supported (>= 1 consistent neighbor)
                  bool lower_supported = false;
                  for (int sx_d = -1; sx_d <= 1 && !lower_supported; ++sx_d) {
                    const int anx = nix + sx_d;
                    if (anx < 0 || anx >= nx_) {
                      continue;
                    }
                    const size_t arow = static_cast<size_t>(anx) * ny_sz;
                    for (int sy_d = -1; sy_d <= 1; ++sy_d) {
                      if (sx_d == 0 && sy_d == 0) {
                        continue;
                      }
                      const int any = niy + sy_d;
                      if (any < 0 || any >= ny_) {
                        continue;
                      }
                      const ColInfo &aci =
                          cols_[arow + static_cast<size_t>(any)];
                      if (aci.valid && aci.has_surface &&
                          std::abs(aci.z_surf - nci.z_surf) <= 0.10) {
                        lower_supported = true;
                        break;
                      }
                    }
                  }
                  if (lower_supported) {
                    dropoff_dirs++;
                  }
                  break;
                }
                if (nci.has_body_obs &&
                    nci.first_body_pt.z() > z_here + min_clearance_) {
                  break;
                }
                if (nci.has_surface) {
                  break;
                }
              }
            }
            if (dropoff_dirs >= 2) {
              is_dropoff = true;
            }
          }

          // 3b: Crisp immediate step check + 7x7 outlier-rejected plane-fit
          // slope (skip under TUNNEL_OVERHEAD so ramp quantization under beams
          // never turns a tunnel floor into STEEP_SLOPE).
          if (!is_dropoff && !has_overhead) {
            int step_votes = 0;
            double sum_x = 0.0, sum_y = 0.0, sum_z = 0.0;
            double sum_xx = 0.0, sum_xy = 0.0, sum_yy = 0.0;
            double sum_xz = 0.0, sum_yz = 0.0;
            double z_patch_min = z_here;
            double z_patch_max = z_here;
            int fit_cnt = 0;

            for (int dx = -kSlopeRadius; dx <= kSlopeRadius; ++dx) {
              const int nix = ix + dx;
              if (nix < 0 || nix >= nx_) {
                continue;
              }
              const double ox = static_cast<double>(dx) * resolution_;
              const int lut_row = (dx + kSlopeRadius) * kSlopeSize;
              const size_t nrow_off = static_cast<size_t>(nix) * ny_sz;

              for (int dy = -kSlopeRadius; dy <= kSlopeRadius; ++dy) {
                const int niy = iy + dy;
                if (niy < 0 || niy >= ny_) {
                  continue;
                }
                const size_t n_idx = nrow_off + static_cast<size_t>(niy);
                if (!z_smooth_valid_[n_idx]) {
                  continue;
                }

                const double nz_val = z_smooth_[n_idx];
                const double dz = nz_val - z_here;

                if (dx != 0 || dy != 0) {
                  const double dist_xy = nbr_dist_lut_[static_cast<size_t>(
                      lut_row + dy + kSlopeRadius)];
                  if (dist_xy <= 0.11 && dz >= step_height_thresh_) {
                    step_votes++;
                  }
                }

                // Reject curb/wall-base outliers (> step_height_thresh_) from
                // the 7x7 plane fit so corridor floors stay flat.
                if (std::abs(dz) <= step_height_thresh_) {
                  const double oy = static_cast<double>(dy) * resolution_;
                  sum_x += ox;
                  sum_y += oy;
                  sum_z += dz;
                  sum_xx += ox * ox;
                  sum_xy += ox * oy;
                  sum_yy += oy * oy;
                  sum_xz += ox * dz;
                  sum_yz += oy * dz;
                  if (nz_val < z_patch_min) {
                    z_patch_min = nz_val;
                  }
                  if (nz_val > z_patch_max) {
                    z_patch_max = nz_val;
                  }
                  fit_cnt++;
                }
              }
            }

            if (step_votes >= 2) {
              is_steep_or_step = true;
            } else if (fit_cnt >= 14 && (z_patch_max - z_patch_min) >= 0.12) {
              const double inv_n = 1.0 / static_cast<double>(fit_cnt);
              const double mx = sum_x * inv_n;
              const double my = sum_y * inv_n;
              const double mz = sum_z * inv_n;
              const double cxx = sum_xx - sum_x * mx;
              const double cxy = sum_xy - sum_x * my;
              const double cyy = sum_yy - sum_y * my;
              const double cxz = sum_xz - sum_x * mz;
              const double cyz = sum_yz - sum_y * mz;
              const double det = cxx * cyy - cxy * cxy;
              if (cxx > 1e-4 && cyy > 1e-4 && det > 1e-5) {
                const double gx = (cyy * cxz - cxy * cyz) / det;
                const double gy = (cxx * cyz - cxy * cxz) / det;
                const double slope_tan = std::sqrt(gx * gx + gy * gy);
                if (slope_tan > max_slope_tan * 1.15) {
                  if (mz < -0.04 && slope_tan >= drop_slope_tan_) {
                    is_dropoff = true;
                  } else {
                    is_steep_or_step = true;
                  }
                }
              }
            }
          }
        }

        if (has_body_obs) {
          sem_grid_[c_idx] = SemanticType::BODY_OBSTACLE;
        } else if (has_overhead) {
          sem_grid_[c_idx] = is_dropoff ? SemanticType::DROP_OFF
                                        : SemanticType::TUNNEL_OVERHEAD;
        } else if (is_dropoff) {
          sem_grid_[c_idx] = SemanticType::DROP_OFF;
        } else if (is_steep_or_step) {
          sem_grid_[c_idx] = SemanticType::STEEP_SLOPE;
        } else if (has_surface) {
          sem_grid_[c_idx] = SemanticType::SURFACE;
        }
      }
    }

    // Stage 3.5: 1-pass morphological filter on STEEP_SLOPE (>=2) and DROP_OFF
    // (>=3) — eliminates isolated specks and 2-cell noise pairs on fast turns.
    auto denoiseClass = [&](SemanticType target_sem, int min_nbrs) {
      for (size_t i = 0; i < total_cols; ++i) {
        raw_body_obs_[i] = (sem_grid_[i] == target_sem) ? 1 : 0;
      }
      for (int ix = 0; ix < nx_; ++ix) {
        const size_t row_off = static_cast<size_t>(ix) * ny_sz;
        for (int iy = 0; iy < ny_; ++iy) {
          const size_t idx = row_off + static_cast<size_t>(iy);
          if (!raw_body_obs_[idx]) {
            continue;
          }
          int nbr_same = 0;
          for (int dx = -1; dx <= 1; ++dx) {
            const int nix = ix + dx;
            if (nix < 0 || nix >= nx_) {
              continue;
            }
            for (int dy = -1; dy <= 1; ++dy) {
              if (dx == 0 && dy == 0) {
                continue;
              }
              const int niy = iy + dy;
              if (niy < 0 || niy >= ny_) {
                continue;
              }
              if (raw_body_obs_[static_cast<size_t>(nix) * ny_sz +
                                static_cast<size_t>(niy)]) {
                nbr_same++;
              }
            }
          }
          if (nbr_same < min_nbrs) {
            sem_grid_[idx] = SemanticType::SURFACE;
          }
        }
      }
    };
    denoiseClass(SemanticType::STEEP_SLOPE, 2);
    denoiseClass(SemanticType::DROP_OFF, 3);

    // Stage 4a: Update per-column 2D Schmitt-trigger hysteresis (0..4,
    // activate at >=2, clear at ==0) for both lethal obstacles and
    // TUNNEL_OVERHEAD, unifying terrain_grid, obstacle_points, and layer_type.
    for (int ix = 0; ix < nx_; ++ix) {
      const int gx = origin_gx_ + ix;
      const int wx_idx = wrapCoord(gx, nx_);
      const double cell_wx = (static_cast<double>(gx) + 0.5) * resolution_;
      const double rdx = cell_wx - r_x;
      const size_t row_off = static_cast<size_t>(ix) * ny_sz;
      const size_t ring_row_off = static_cast<size_t>(wx_idx) * ny_sz;

      for (int iy = 0; iy < ny_; ++iy) {
        const int gy = origin_gy_ + iy;
        const int wy_idx = wrapCoord(gy, ny_);
        const double cell_wy = (static_cast<double>(gy) + 0.5) * resolution_;
        const double rdy = cell_wy - r_y;
        const size_t c_idx = row_off + static_cast<size_t>(iy);
        const size_t r_cidx = ring_row_off + static_cast<size_t>(wy_idx);

        const SemanticType sem = sem_grid_[c_idx];
        const bool inside_self = (rdx * rdx + rdy * rdy) < self_r_sq;
        const bool raw_lethal =
            (!inside_self && (sem == SemanticType::BODY_OBSTACLE ||
                              sem == SemanticType::DROP_OFF ||
                              sem == SemanticType::STEEP_SLOPE));
        const bool raw_overhead =
            (!inside_self && sem == SemanticType::TUNNEL_OVERHEAD);

        // Obstacle Schmitt trigger (0..2, latch >=2, clear ==0)
        if (inside_self) {
          obs_confirm_cnt_[r_cidx] = 0;
          obs_active_[r_cidx] = 0;
        } else if (raw_lethal) {
          if (obs_confirm_cnt_[r_cidx] < 2) {
            obs_confirm_cnt_[r_cidx]++;
          }
          if (obs_confirm_cnt_[r_cidx] >= 2) {
            obs_active_[r_cidx] = 1;
          }
          obs_sem_[r_cidx] = static_cast<uint8_t>(sem);
          obs_z_[r_cidx] =
              (sem == SemanticType::BODY_OBSTACLE)
                  ? static_cast<float>(cols_[c_idx].first_body_pt.z())
                  : static_cast<float>(cols_[c_idx].z_surf + 0.12);
        } else {
          if (obs_confirm_cnt_[r_cidx] > 0) {
            obs_confirm_cnt_[r_cidx]--;
          }
          if (obs_confirm_cnt_[r_cidx] == 0) {
            obs_active_[r_cidx] = 0;
          }
        }

        // Overhead Schmitt trigger (0..2, latch >=2, clear ==0; suppressed
        // whenever column is an active obstacle or inside self-cylinder).
        if (inside_self || obs_active_[r_cidx] != 0) {
          ov_confirm_cnt_[r_cidx] = 0;
          ov_active_[r_cidx] = 0;
        } else if (raw_overhead) {
          if (ov_confirm_cnt_[r_cidx] < 2) {
            ov_confirm_cnt_[r_cidx]++;
          }
          if (ov_confirm_cnt_[r_cidx] >= 2) {
            ov_active_[r_cidx] = 1;
          }
          ov_z_[r_cidx] =
              static_cast<float>(cols_[c_idx].first_overhead_pt.z());
        } else {
          if (ov_confirm_cnt_[r_cidx] > 0) {
            ov_confirm_cnt_[r_cidx]--;
          }
          if (ov_confirm_cnt_[r_cidx] == 0) {
            ov_active_[r_cidx] = 0;
          }
        }

        active_obs_grid_[c_idx] = obs_active_[r_cidx];
      }
    }

    // Stage 4b: Emit OccupancyGrid & PointCloud2 buffers with post-hysteresis
    // isolated-speck suppression (>= 1 active 8-neighbor required for lethal).
    std::fill(terrain_grid_buf_.begin(), terrain_grid_buf_.end(), -1);
    ground_pts_buf_.clear();
    obs_pts_buf_.clear();
    overhead_pts_buf_.clear();
    debug_pts_buf_.clear();

    for (int ix = 0; ix < nx_; ++ix) {
      const int gx = origin_gx_ + ix;
      const int wx_idx = wrapCoord(gx, nx_);
      const double cell_wx = (static_cast<double>(gx) + 0.5) * resolution_;
      const size_t row_off = static_cast<size_t>(ix) * ny_sz;
      const size_t ring_row_off = static_cast<size_t>(wx_idx) * ny_sz;

      for (int iy = 0; iy < ny_; ++iy) {
        const int gy = origin_gy_ + iy;
        const int wy_idx = wrapCoord(gy, ny_);
        const double cell_wy = (static_cast<double>(gy) + 0.5) * resolution_;
        const size_t c_idx = row_off + static_cast<size_t>(iy);
        const size_t r_cidx = ring_row_off + static_cast<size_t>(wy_idx);

        bool confirmed_lethal = (active_obs_grid_[c_idx] != 0);
        // Explicit self-robot mask in Stage 4b (guarantees 0 self-robot leaks)
        const double rdx_b = cell_wx - r_x;
        const double rdy_b = cell_wy - r_y;
        if (rdx_b * rdx_b + rdy_b * rdy_b < self_r_sq) {
          confirmed_lethal = false;
        }
        if (confirmed_lethal) {
          // Post-hysteresis 8-neighbor speck filter: require >= 1 active
          // 8-neighbor (kills lone 1-cell noise specks while preserving sparse
          // boxes, thin wall edges, and steps; 2-frame Schmitt trigger already
          // blocks 1-frame transient noise).
          int active_nbr_cnt = 0;
          for (int dx = -1; dx <= 1 && active_nbr_cnt < 1; ++dx) {
            const int nix = ix + dx;
            if (nix < 0 || nix >= nx_) {
              continue;
            }
            const size_t nrow = static_cast<size_t>(nix) * ny_sz;
            for (int dy = -1; dy <= 1; ++dy) {
              if (dx == 0 && dy == 0) {
                continue;
              }
              const int niy = iy + dy;
              if (niy < 0 || niy >= ny_) {
                continue;
              }
              if (active_obs_grid_[nrow + static_cast<size_t>(niy)] != 0) {
                active_nbr_cnt++;
                break;
              }
            }
          }
          if (active_nbr_cnt < 1) {
            confirmed_lethal = false;
          }
        }

        const ColInfo &ci = cols_[c_idx];
        const bool confirmed_overhead =
            (!confirmed_lethal && ov_active_[r_cidx] != 0);

        SemanticType vis_sem = SemanticType::UNKNOWN;
        float z_vis = static_cast<float>(r_z + 0.03);

        if (confirmed_lethal) {
          // ROS OccupancyGrid row-major layout: data[iy * width + ix]
          terrain_grid_buf_[static_cast<size_t>(iy) * static_cast<size_t>(nx_) +
                            static_cast<size_t>(ix)] = 100;
          const double oz = static_cast<double>(obs_z_[r_cidx]);
          obs_pts_buf_.emplace_back(cell_wx, cell_wy, oz);

          const SemanticType latched =
              static_cast<SemanticType>(obs_sem_[r_cidx]);
          vis_sem = (latched == SemanticType::BODY_OBSTACLE ||
                     latched == SemanticType::DROP_OFF ||
                     latched == SemanticType::STEEP_SLOPE)
                        ? latched
                        : SemanticType::BODY_OBSTACLE;
          z_vis = static_cast<float>(oz + 0.03);
        } else if (confirmed_overhead) {
          const double ovz = static_cast<double>(ov_z_[r_cidx]);
          if (pub_overhead) {
            overhead_pts_buf_.emplace_back(cell_wx, cell_wy, ovz);
          }
          if (ci.valid && ci.has_surface && pub_ground) {
            ground_pts_buf_.emplace_back(ci.wx, ci.wy, ci.z_surf);
          }
          vis_sem = SemanticType::TUNNEL_OVERHEAD;
          z_vis = static_cast<float>(ovz);
        } else if (ci.valid && ci.has_surface) {
          if (pub_ground) {
            ground_pts_buf_.emplace_back(ci.wx, ci.wy, ci.z_surf);
          }
          vis_sem = SemanticType::SURFACE;
          z_vis = static_cast<float>(ci.z_surf + 0.03);
        }

        if (pub_debug && vis_sem != SemanticType::UNKNOWN) {
          uint8_t r = 0, g = 0, b = 0;
          switch (vis_sem) {
          case SemanticType::SURFACE:
            r = 40;
            g = 220;
            b = 40;
            break;
          case SemanticType::BODY_OBSTACLE:
            r = 240;
            g = 40;
            b = 40;
            break;
          case SemanticType::STEEP_SLOPE:
            r = 255;
            g = 90;
            b = 0;
            break;
          case SemanticType::TUNNEL_OVERHEAD:
            r = 40;
            g = 140;
            b = 255;
            break;
          case SemanticType::DROP_OFF:
            r = 255;
            g = 220;
            b = 0;
            break;
          default:
            break;
          }
          const uint32_t rgb_u32 = (static_cast<uint32_t>(r) << 16) |
                                   (static_cast<uint32_t>(g) << 8) |
                                   static_cast<uint32_t>(b);
          float rgb_f;
          std::memcpy(&rgb_f, &rgb_u32, sizeof(float));
          debug_pts_buf_.push_back({static_cast<float>(cell_wx),
                                    static_cast<float>(cell_wy), z_vis, rgb_f});
        }
      }
    }

    // O(1) swap out of locked buffers before serialization & publish
    terrain_grid_out.swap(terrain_grid_buf_);
    ground_pts_out.swap(ground_pts_buf_);
    obs_pts_out.swap(obs_pts_buf_);
    overhead_pts_out.swap(overhead_pts_buf_);
    debug_pts_out.swap(debug_pts_buf_);
    // Restore terrain_grid_buf_ size for next frame
    terrain_grid_buf_.resize(total_cols, -1);
  } // mutex_ released here!

  // 1. Publish atomic OccupancyGrid for RogTerrainLayer
  nav_msgs::msg::OccupancyGrid grid_msg;
  grid_msg.header.frame_id = odom_frame_;
  grid_msg.header.stamp = stamp;
  grid_msg.info.map_load_time = stamp;
  grid_msg.info.resolution = static_cast<float>(resolution_);
  grid_msg.info.width = static_cast<uint32_t>(nx_);
  grid_msg.info.height = static_cast<uint32_t>(ny_);
  grid_msg.info.origin.position.x = grid_origin_x;
  grid_msg.info.origin.position.y = grid_origin_y;
  grid_msg.info.origin.position.z = r_z;
  grid_msg.info.origin.orientation.w = 1.0;
  grid_msg.data = std::move(terrain_grid_out);
  terrain_grid_pub_->publish(grid_msg);

  // 2. Publish obstacle_points (for slam:=True & diagnostics)
  sensor_msgs::msg::PointCloud2 o_msg;
  fillXYZCloud(obs_pts_out, odom_frame_, stamp, o_msg);
  obstacle_pub_->publish(o_msg);

  // 3. Publish optional debug/ground/overhead clouds only when subscribed
  if (pub_debug) {
    sensor_msgs::msg::PointCloud2 dbg_msg;
    dbg_msg.header.frame_id = odom_frame_;
    dbg_msg.header.stamp = stamp;
    dbg_msg.height = 1;
    dbg_msg.width = static_cast<uint32_t>(debug_pts_out.size());
    dbg_msg.is_dense = true;
    sensor_msgs::PointCloud2Modifier dbg_mod(dbg_msg);
    dbg_mod.setPointCloud2Fields(4, "x", 1,
                                 sensor_msgs::msg::PointField::FLOAT32, "y", 1,
                                 sensor_msgs::msg::PointField::FLOAT32, "z", 1,
                                 sensor_msgs::msg::PointField::FLOAT32, "rgb",
                                 1, sensor_msgs::msg::PointField::FLOAT32);
    dbg_mod.resize(debug_pts_out.size());
    sensor_msgs::PointCloud2Iterator<float> dx(dbg_msg, "x"), dy(dbg_msg, "y"),
        dz(dbg_msg, "z"), drgb(dbg_msg, "rgb");
    for (const auto &pt : debug_pts_out) {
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
    fillXYZCloud(ground_pts_out, odom_frame_, stamp, g_msg);
    ground_pub_->publish(g_msg);
  }

  if (pub_overhead) {
    sensor_msgs::msg::PointCloud2 ov_msg;
    fillXYZCloud(overhead_pts_out, odom_frame_, stamp, ov_msg);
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
