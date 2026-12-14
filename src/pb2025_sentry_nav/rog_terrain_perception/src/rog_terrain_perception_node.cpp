#include "rog_terrain_perception/rog_terrain_perception_node.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <unordered_map>

#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/LinearMath/Transform.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace rog_terrain_perception {

namespace {
inline int wrapCoord(int v, int n) {
  int r = v % n;
  return r < 0 ? r + n : r;
}

inline int64_t packMacro(int mx, int my) {
  return (static_cast<int64_t>(mx) << 32) ^
         (static_cast<int64_t>(my) & 0xffffffffLL);
}

void fillXYZCloud(const std::vector<Eigen::Vector3d> &pts_global,
                  const tf2::Transform &tf_to_target,
                  const std::string &frame_id, const rclcpp::Time &stamp,
                  sensor_msgs::msg::PointCloud2 &out) {
  out.header.frame_id = frame_id;
  out.header.stamp = stamp;
  out.height = 1;
  out.width = static_cast<uint32_t>(pts_global.size());
  out.is_dense = true;
  sensor_msgs::PointCloud2Modifier mod(out);
  mod.setPointCloud2FieldsByString(1, "xyz");
  mod.resize(pts_global.size());
  sensor_msgs::PointCloud2Iterator<float> ox(out, "x"), oy(out, "y"),
      oz(out, "z");
  for (const auto &gp : pts_global) {
    const tf2::Vector3 rp = tf_to_target(tf2::Vector3(gp.x(), gp.y(), gp.z()));
    *ox = static_cast<float>(rp.x());
    *oy = static_cast<float>(rp.y());
    *oz = static_cast<float>(rp.z());
    ++ox;
    ++oy;
    ++oz;
  }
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
  publish_rate_ = declare_parameter<double>("publish_rate", 10.0);

  resolution_ = std::max(0.02, declare_parameter<double>("resolution", 0.05));
  window_size_x_ = declare_parameter<double>("window_size_x", 12.0);
  window_size_y_ = declare_parameter<double>("window_size_y", 12.0);
  window_size_z_ = declare_parameter<double>("window_size_z", 2.5);

  l_hit_ = declare_parameter<int>("l_hit", 25);
  l_miss_ = declare_parameter<int>("l_miss", 8);
  l_min_ = declare_parameter<int>("l_min", -80);
  l_max_ = declare_parameter<int>("l_max", 150);
  l_occ_thresh_ = declare_parameter<int>("l_occ_thresh", 20);

  min_clearance_ = declare_parameter<double>("min_clearance", 0.08);
  robot_height_ = declare_parameter<double>("robot_height", 0.235);
  overhead_max_height_ = declare_parameter<double>("overhead_max_height", 0.80);
  max_slope_deg_ = declare_parameter<double>("max_slope_deg", 18.5);
  max_drop_height_ = declare_parameter<double>("max_drop_height", 0.14);
  drop_slope_tan_ = declare_parameter<double>("drop_slope_tan", 0.445);
  max_data_range_ = declare_parameter<double>("max_data_range", 10.0);
  enable_raycasting_ = declare_parameter<bool>("enable_raycasting", true);

  nx_ =
      std::max(20, static_cast<int>(std::round(window_size_x_ / resolution_)));
  ny_ =
      std::max(20, static_cast<int>(std::round(window_size_y_ / resolution_)));
  nz_ =
      std::max(10, static_cast<int>(std::round(window_size_z_ / resolution_)));
  half_nx_ = nx_ / 2;
  half_ny_ = ny_ / 2;

  const size_t total_voxels = static_cast<size_t>(nx_) *
                              static_cast<size_t>(ny_) *
                              static_cast<size_t>(nz_);
  log_odds_.assign(total_voxels, 0);
  last_hit_frame_.assign(total_voxels, 0);
  last_miss_frame_.assign(total_voxels, 0);

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  ground_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "rog_terrain/ground_points", rclcpp::SensorDataQoS());
  obstacle_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "rog_terrain/obstacle_points", rclcpp::SensorDataQoS());
  overhead_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "rog_terrain/overhead_points", rclcpp::SensorDataQoS());
  layer_type_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "rog_terrain/layer_type", rclcpp::SensorDataQoS());

  cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      cloud_topic_, rclcpp::SensorDataQoS(),
      std::bind(&RogTerrainPerceptionNode::cloudCallback, this,
                std::placeholders::_1));

  const auto period =
      std::chrono::duration<double>(1.0 / std::max(1.0, publish_rate_));
  timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(period),
      std::bind(&RogTerrainPerceptionNode::processAndPublish, this));

  RCLCPP_INFO(get_logger(),
              "RogTerrainPerceptionNode started: cloud=%s odom=%s "
              "grid=%dx%dx%d (res=%.2fm)",
              cloud_topic_.c_str(), odom_frame_.c_str(), nx_, ny_, nz_,
              resolution_);
}

size_t RogTerrainPerceptionNode::ringIndex(int gx, int gy, int gz) const {
  const int wx = wrapCoord(gx, nx_);
  const int wy = wrapCoord(gy, ny_);
  const int wz = wrapCoord(gz, nz_);
  return (static_cast<size_t>(wx) * static_cast<size_t>(ny_) +
          static_cast<size_t>(wy)) *
             static_cast<size_t>(nz_) +
         static_cast<size_t>(wz);
}

void RogTerrainPerceptionNode::clearVoxel(int gx, int gy, int gz) {
  const size_t idx = ringIndex(gx, gy, gz);
  log_odds_[idx] = 0;
  last_hit_frame_[idx] = 0;
  last_miss_frame_[idx] = 0;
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
    origin_gx_ = new_gx;
    origin_gy_ = new_gy;
    origin_gz_ = new_gz;
    return;
  }

  if (dx > 0) {
    for (int x = origin_gx_; x < origin_gx_ + dx; ++x)
      for (int y = origin_gy_; y < origin_gy_ + ny_; ++y)
        for (int z = origin_gz_; z < origin_gz_ + nz_; ++z)
          clearVoxel(x, y, z);
  } else if (dx < 0) {
    for (int x = origin_gx_ + nx_ + dx; x < origin_gx_ + nx_; ++x)
      for (int y = origin_gy_; y < origin_gy_ + ny_; ++y)
        for (int z = origin_gz_; z < origin_gz_ + nz_; ++z)
          clearVoxel(x, y, z);
  }

  if (dy > 0) {
    for (int x = new_gx; x < new_gx + nx_; ++x)
      for (int y = origin_gy_; y < origin_gy_ + dy; ++y)
        for (int z = origin_gz_; z < origin_gz_ + nz_; ++z)
          clearVoxel(x, y, z);
  } else if (dy < 0) {
    for (int x = new_gx; x < new_gx + nx_; ++x)
      for (int y = origin_gy_ + ny_ + dy; y < origin_gy_ + ny_; ++y)
        for (int z = origin_gz_; z < origin_gz_ + nz_; ++z)
          clearVoxel(x, y, z);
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

void RogTerrainPerceptionNode::cloudCallback(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
  if (!msg || msg->data.empty() || msg->point_step == 0) {
    return;
  }

  tf2::Transform cloud_to_odom;
  cloud_to_odom.setIdentity();
  if (msg->header.frame_id != odom_frame_) {
    try {
      auto tf_msg = tf_buffer_->lookupTransform(
          odom_frame_, msg->header.frame_id, msg->header.stamp,
          tf2::durationFromSec(tf_timeout_));
      tf2::fromMsg(tf_msg.transform, cloud_to_odom);
    } catch (const tf2::TransformException &) {
      try {
        auto tf_msg = tf_buffer_->lookupTransform(
            odom_frame_, msg->header.frame_id, tf2::TimePointZero);
        tf2::fromMsg(tf_msg.transform, cloud_to_odom);
      } catch (const tf2::TransformException &) {
        return;
      }
    }
  }

  double sx = 0.0, sy = 0.0, sz = 0.21;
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
    try {
      auto tf_sens = tf_buffer_->lookupTransform(odom_frame_, sensor_frame_,
                                                 tf2::TimePointZero);
      sx = tf_sens.transform.translation.x;
      sy = tf_sens.transform.translation.y;
      sz = tf_sens.transform.translation.z;
      have_sensor_origin = true;
    } catch (const tf2::TransformException &) {
    }
  }

  double r_x = sx, r_y = sy, r_z = sz - 0.21;
  try {
    auto tf_rob = tf_buffer_->lookupTransform(odom_frame_, robot_frame_,
                                              tf2::TimePointZero);
    r_x = tf_rob.transform.translation.x;
    r_y = tf_rob.transform.translation.y;
    r_z = tf_rob.transform.translation.z;
  } catch (const tf2::TransformException &) {
  }

  std::lock_guard<std::mutex> lock(mutex_);

  const int new_ox = static_cast<int>(std::floor(r_x / resolution_)) - half_nx_;
  const int new_oy = static_cast<int>(std::floor(r_y / resolution_)) - half_ny_;
  const int new_oz = static_cast<int>(std::floor((r_z - 0.45) / resolution_));
  slideWindow(new_ox, new_oy, new_oz);

  frame_id_++;
  if (frame_id_ == 0) {
    std::fill(last_hit_frame_.begin(), last_hit_frame_.end(), 0);
    std::fill(last_miss_frame_.begin(), last_miss_frame_.end(), 0);
    frame_id_ = 1;
  }

  const double ray_step = resolution_ * 0.9;
  const double max_range_sq = max_data_range_ * max_data_range_;

  sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
  sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
  sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");

  for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
    if (!std::isfinite(*iter_x) || !std::isfinite(*iter_y) ||
        !std::isfinite(*iter_z)) {
      continue;
    }
    tf2::Vector3 p = cloud_to_odom(tf2::Vector3(*iter_x, *iter_y, *iter_z));
    const double dx = p.x() - sx;
    const double dy = p.y() - sy;
    const double dz = p.z() - sz;
    const double dist_sq = dx * dx + dy * dy + dz * dz;
    if (dist_sq < 0.04 || dist_sq > max_range_sq) {
      continue;
    }

    const int egx = static_cast<int>(std::floor(p.x() / resolution_));
    const int egy = static_cast<int>(std::floor(p.y() / resolution_));
    const int egz = static_cast<int>(std::floor(p.z() / resolution_));

    if (egx >= origin_gx_ && egx < origin_gx_ + nx_ && egy >= origin_gy_ &&
        egy < origin_gy_ + ny_ && egz >= origin_gz_ && egz < origin_gz_ + nz_) {
      const size_t eidx = ringIndex(egx, egy, egz);
      if (last_hit_frame_[eidx] != frame_id_) {
        last_hit_frame_[eidx] = frame_id_;
        log_odds_[eidx] = static_cast<int16_t>(
            std::min<int>(l_max_, static_cast<int>(log_odds_[eidx]) + l_hit_));
      }
    }

    if (enable_raycasting_ && have_sensor_origin) {
      const double dist = std::sqrt(dist_sq);
      const double inv_d = 1.0 / dist;
      const double ux = dx * inv_d;
      const double uy = dy * inv_d;
      const double uz = dz * inv_d;
      const double max_d = dist - resolution_ * 1.2;
      for (double d = 0.25; d < max_d; d += ray_step) {
        const int rx =
            static_cast<int>(std::floor((sx + ux * d) / resolution_));
        const int ry =
            static_cast<int>(std::floor((sy + uy * d) / resolution_));
        const int rz =
            static_cast<int>(std::floor((sz + uz * d) / resolution_));
        if (rx < origin_gx_ || rx >= origin_gx_ + nx_ || ry < origin_gy_ ||
            ry >= origin_gy_ + ny_ || rz < origin_gz_ ||
            rz >= origin_gz_ + nz_) {
          continue;
        }
        if (rx == egx && ry == egy && rz == egz) {
          continue;
        }
        const size_t ridx = ringIndex(rx, ry, rz);
        if (last_hit_frame_[ridx] != frame_id_ &&
            last_miss_frame_[ridx] != frame_id_) {
          last_miss_frame_[ridx] = frame_id_;
          if (log_odds_[ridx] > l_min_) {
            log_odds_[ridx] = static_cast<int16_t>(std::max<int>(
                l_min_, static_cast<int>(log_odds_[ridx]) - l_miss_));
          }
        }
      }
    }
  }

  has_new_cloud_ = true;
}

void RogTerrainPerceptionNode::processAndPublish() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!window_initialized_ || !has_new_cloud_) {
    return;
  }
  has_new_cloud_ = false;

  constexpr int kMacroSpan = 5; // 5 * 0.05m = 0.25m
  struct MacroAccum {
    double min_z{std::numeric_limits<double>::max()};
    std::vector<Eigen::Vector3d> pts;
  };
  std::unordered_map<int64_t, MacroAccum> macro_map;
  macro_map.reserve(
      static_cast<size_t>((nx_ / kMacroSpan + 2) * (ny_ / kMacroSpan + 2)));

  for (int gx = origin_gx_; gx < origin_gx_ + nx_; ++gx) {
    const double wx = (static_cast<double>(gx) + 0.5) * resolution_;
    const int mx =
        static_cast<int>(std::floor(static_cast<double>(gx) / kMacroSpan));
    for (int gy = origin_gy_; gy < origin_gy_ + ny_; ++gy) {
      const double wy = (static_cast<double>(gy) + 0.5) * resolution_;
      const int my =
          static_cast<int>(std::floor(static_cast<double>(gy) / kMacroSpan));
      double min_occ_z = std::numeric_limits<double>::max();
      for (int gz = origin_gz_; gz < origin_gz_ + nz_; ++gz) {
        if (log_odds_[ringIndex(gx, gy, gz)] >= l_occ_thresh_) {
          min_occ_z = (static_cast<double>(gz) + 0.5) * resolution_;
          break;
        }
      }
      if (min_occ_z < std::numeric_limits<double>::max()) {
        auto &ma = macro_map[packMacro(mx, my)];
        ma.min_z = std::min(ma.min_z, min_occ_z);
        ma.pts.emplace_back(wx, wy, min_occ_z);
      }
    }
  }

  struct PlaneFit {
    bool valid{false};
    Eigen::Vector3d c{Eigen::Vector3d::Zero()};
    Eigen::Vector3d n{Eigen::Vector3d::UnitZ()};
    double slope_deg{0.0};
  };
  std::unordered_map<int64_t, PlaneFit> plane_map;
  plane_map.reserve(macro_map.size());

  for (const auto &kv : macro_map) {
    const int mx = static_cast<int>(kv.first >> 32);
    const int my =
        static_cast<int>(static_cast<int32_t>(kv.first & 0xffffffffLL));
    std::vector<Eigen::Vector3d> pts;
    pts.reserve(64);
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        auto it = macro_map.find(packMacro(mx + dx, my + dy));
        if (it != macro_map.end()) {
          for (const auto &p : it->second.pts) {
            if (p.z() <= it->second.min_z + 0.16) {
              pts.push_back(p);
            }
          }
        }
      }
    }
    PlaneFit pf;
    if (pts.size() >= 6) {
      Eigen::Vector3d mean = Eigen::Vector3d::Zero();
      for (const auto &p : pts)
        mean += p;
      mean /= static_cast<double>(pts.size());
      Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
      for (const auto &p : pts) {
        Eigen::Vector3d d = p - mean;
        cov.noalias() += d * d.transpose();
      }
      cov /= static_cast<double>(pts.size());
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
      if (es.info() == Eigen::Success) {
        Eigen::Vector3d n = es.eigenvectors().col(0);
        if (n.z() < 0.0)
          n = -n;
        if (n.norm() > 1e-6) {
          pf.valid = true;
          pf.c = mean;
          pf.n = n.normalized();
          pf.slope_deg =
              std::acos(std::clamp(pf.n.z(), -1.0, 1.0)) * 180.0 / M_PI;
        }
      }
    } else if (!pts.empty()) {
      Eigen::Vector3d mean = Eigen::Vector3d::Zero();
      for (const auto &p : pts)
        mean += p;
      pf.valid = true;
      pf.c = mean / static_cast<double>(pts.size());
      pf.n = Eigen::Vector3d::UnitZ();
      pf.slope_deg = 0.0;
    }
    plane_map.emplace(kv.first, pf);
  }

  std::vector<Eigen::Vector3d> ground_pts_odom;
  std::vector<Eigen::Vector3d> obs_pts_odom;
  std::vector<Eigen::Vector3d> overhead_pts_odom;
  std::vector<std::array<float, 4>> debug_pts;
  ground_pts_odom.reserve(4096);
  obs_pts_odom.reserve(2048);
  overhead_pts_odom.reserve(512);
  debug_pts.reserve(4096);

  for (int gx = origin_gx_; gx < origin_gx_ + nx_; ++gx) {
    const double wx = (static_cast<double>(gx) + 0.5) * resolution_;
    const int mx =
        static_cast<int>(std::floor(static_cast<double>(gx) / kMacroSpan));
    for (int gy = origin_gy_; gy < origin_gy_ + ny_; ++gy) {
      const double wy = (static_cast<double>(gy) + 0.5) * resolution_;
      const int my =
          static_cast<int>(std::floor(static_cast<double>(gy) / kMacroSpan));

      PlaneFit pf;
      auto pit = plane_map.find(packMacro(mx, my));
      if (pit != plane_map.end() && pit->second.valid) {
        pf = pit->second;
      } else {
        int best_d2 = 999;
        for (int dx = -2; dx <= 2; ++dx) {
          for (int dy = -2; dy <= 2; ++dy) {
            auto nit = plane_map.find(packMacro(mx + dx, my + dy));
            if (nit != plane_map.end() && nit->second.valid) {
              const int d2 = dx * dx + dy * dy;
              if (d2 < best_d2) {
                best_d2 = d2;
                pf = nit->second;
              }
            }
          }
        }
      }
      if (!pf.valid) {
        continue;
      }

      bool has_surface = false;
      bool has_body_obs = false;
      bool has_overhead = false;
      double lowest_surf_z = pf.c.z();
      Eigen::Vector3d first_body_pt = pf.c;
      Eigen::Vector3d first_overhead_pt = pf.c;

      for (int gz = origin_gz_; gz < origin_gz_ + nz_; ++gz) {
        if (log_odds_[ringIndex(gx, gy, gz)] < l_occ_thresh_) {
          continue;
        }
        const double wz = (static_cast<double>(gz) + 0.5) * resolution_;
        const Eigen::Vector3d p(wx, wy, wz);
        const double h_perp = pf.n.dot(p - pf.c);

        if (h_perp >= -0.08 && h_perp < min_clearance_) {
          if (!has_surface)
            lowest_surf_z = wz;
          has_surface = true;
        } else if (h_perp >= min_clearance_ && h_perp < robot_height_) {
          if (!has_body_obs)
            first_body_pt = p;
          has_body_obs = true;
        } else if (h_perp >= robot_height_ && h_perp <= overhead_max_height_) {
          if (!has_overhead)
            first_overhead_pt = p;
          has_overhead = true;
        }
      }

      bool is_dropoff = false;
      if (has_surface && !has_body_obs && pf.slope_deg <= max_slope_deg_) {
        for (int dx = -1; dx <= 1 && !is_dropoff; ++dx) {
          for (int dy = -1; dy <= 1 && !is_dropoff; ++dy) {
            if (dx == 0 && dy == 0)
              continue;
            auto nit = plane_map.find(packMacro(mx + dx, my + dy));
            if (nit != plane_map.end() && nit->second.valid &&
                nit->second.slope_deg <= max_slope_deg_) {
              const Eigen::Vector3d diff = pf.c - nit->second.c;
              const double abs_dn = std::abs(pf.n.dot(diff));
              const double dist_xy = std::hypot(diff.x(), diff.y());
              if (abs_dn > max_drop_height_ && dist_xy > 1e-3 &&
                  (std::abs(diff.z()) / dist_xy) > drop_slope_tan_) {
                is_dropoff = true;
              }
            }
          }
        }
      }

      SemanticType sem = SemanticType::UNKNOWN;
      if (pf.slope_deg > max_slope_deg_ && has_surface) {
        sem = SemanticType::STEEP_SLOPE;
        obs_pts_odom.emplace_back(wx, wy, lowest_surf_z + 0.12);
      } else if (has_body_obs) {
        sem = SemanticType::BODY_OBSTACLE;
        obs_pts_odom.push_back(first_body_pt);
      } else if (is_dropoff) {
        sem = SemanticType::DROP_OFF;
        obs_pts_odom.emplace_back(wx, wy, lowest_surf_z + 0.12);
      } else if (has_overhead) {
        sem = SemanticType::TUNNEL_OVERHEAD;
        overhead_pts_odom.push_back(first_overhead_pt);
        if (has_surface) {
          ground_pts_odom.emplace_back(wx, wy, lowest_surf_z);
        }
      } else if (has_surface) {
        sem = SemanticType::SURFACE;
        ground_pts_odom.emplace_back(wx, wy, lowest_surf_z);
      }

      if (sem != SemanticType::UNKNOWN) {
        uint8_t r = 0, g = 0, b = 0;
        switch (sem) {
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
        const float z_vis =
            (sem == SemanticType::TUNNEL_OVERHEAD)
                ? static_cast<float>(lowest_surf_z + robot_height_ + 0.05)
                : static_cast<float>(lowest_surf_z);
        debug_pts.push_back(
            {static_cast<float>(wx), static_cast<float>(wy), z_vis, rgb_f});
      }
    }
  }

  const rclcpp::Time stamp = this->get_clock()->now();

  sensor_msgs::msg::PointCloud2 dbg_msg;
  dbg_msg.header.frame_id = odom_frame_;
  dbg_msg.header.stamp = stamp;
  dbg_msg.height = 1;
  dbg_msg.width = static_cast<uint32_t>(debug_pts.size());
  dbg_msg.is_dense = true;
  sensor_msgs::PointCloud2Modifier dbg_mod(dbg_msg);
  dbg_mod.setPointCloud2Fields(4, "x", 1, sensor_msgs::msg::PointField::FLOAT32,
                               "y", 1, sensor_msgs::msg::PointField::FLOAT32,
                               "z", 1, sensor_msgs::msg::PointField::FLOAT32,
                               "rgb", 1, sensor_msgs::msg::PointField::FLOAT32);
  dbg_mod.resize(debug_pts.size());
  sensor_msgs::PointCloud2Iterator<float> dx(dbg_msg, "x"), dy(dbg_msg, "y"),
      dz(dbg_msg, "z"), drgb(dbg_msg, "rgb");
  for (const auto &pt : debug_pts) {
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

  tf2::Transform odom_to_robot;
  odom_to_robot.setIdentity();
  std::string out_frame = odom_frame_;
  try {
    auto tf_r = tf_buffer_->lookupTransform(robot_frame_, odom_frame_,
                                            tf2::TimePointZero);
    tf2::fromMsg(tf_r.transform, odom_to_robot);
    out_frame = robot_frame_;
  } catch (const tf2::TransformException &) {
  }

  sensor_msgs::msg::PointCloud2 g_msg, o_msg, ov_msg;
  fillXYZCloud(ground_pts_odom, odom_to_robot, out_frame, stamp, g_msg);
  fillXYZCloud(obs_pts_odom, odom_to_robot, out_frame, stamp, o_msg);
  fillXYZCloud(overhead_pts_odom, odom_to_robot, out_frame, stamp, ov_msg);

  ground_pub_->publish(g_msg);
  obstacle_pub_->publish(o_msg);
  overhead_pub_->publish(ov_msg);
}

} // namespace rog_terrain_perception

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(
      std::make_shared<rog_terrain_perception::RogTerrainPerceptionNode>());
  rclcpp::shutdown();
  return 0;
}
