#include "nav2_rog_terrain_costmap_plugin/rog_terrain_layer.hpp"

#include <algorithm>
#include <cmath>

#include "pluginlib/class_list_macros.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Transform.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace nav2_rog_terrain_costmap_plugin {

namespace {
inline unsigned char mapOccupancyToCost(int8_t val) {
  if (val >= 100) {
    return nav2_costmap_2d::LETHAL_OBSTACLE;
  }
  const int scaled = (static_cast<int>(val) * 252) / 99;
  return static_cast<unsigned char>(std::clamp(scaled, 1, 252));
}
} // namespace

RogTerrainLayer::RogTerrainLayer() = default;

RogTerrainLayer::~RogTerrainLayer() { grid_sub_.reset(); }

void RogTerrainLayer::onInitialize() {
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("RogTerrainLayer: node expired");
  }

  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("terrain_grid_topic", rclcpp::ParameterValue(std::string(
                                             "rog_terrain/terrain_grid")));
  declareParameter("transform_tolerance", rclcpp::ParameterValue(0.25));
  declareParameter("max_data_range", rclcpp::ParameterValue(6.0));
  declareParameter("observation_timeout", rclcpp::ParameterValue(2.0));
  declareParameter("footprint_clearing_enabled", rclcpp::ParameterValue(true));

  node->get_parameter(name_ + ".enabled", enabled_);
  node->get_parameter(name_ + ".terrain_grid_topic", terrain_grid_topic_);
  node->get_parameter(name_ + ".transform_tolerance", transform_tolerance_);
  node->get_parameter(name_ + ".max_data_range", max_data_range_);
  node->get_parameter(name_ + ".observation_timeout", observation_timeout_);
  node->get_parameter(name_ + ".footprint_clearing_enabled",
                      footprint_clearing_enabled_);

  global_frame_ = layered_costmap_->getGlobalFrameID();
  default_value_ = nav2_costmap_2d::NO_INFORMATION;

  matchSize();
  current_ = !enabled_;

  RCLCPP_INFO(node->get_logger(),
              "RogTerrainLayer (Atomic OccupancyGrid Mirror) initialized: "
              "enabled=%d global=%s topic=%s max_range=%.2f tf_tol=%.2fs "
              "timeout=%.2fs",
              static_cast<int>(enabled_), global_frame_.c_str(),
              terrain_grid_topic_.c_str(), max_data_range_,
              transform_tolerance_, observation_timeout_);
}

void RogTerrainLayer::activate() {
  auto node = node_.lock();
  if (!node) {
    return;
  }

  reset();

  rclcpp::SubscriptionOptions sub_opts;
  sub_opts.callback_group = callback_group_;
  grid_sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
      terrain_grid_topic_, rclcpp::QoS(1).reliable(),
      std::bind(&RogTerrainLayer::gridCallback, this, std::placeholders::_1),
      sub_opts);
}

void RogTerrainLayer::deactivate() { grid_sub_.reset(); }

void RogTerrainLayer::matchSize() {
  std::lock_guard<std::mutex> lock(mutex_);
  CostmapLayer::matchSize();
  active_indices_.clear();
  last_applied_grid_.reset();
}

void RogTerrainLayer::updateOrigin(double new_origin_x, double new_origin_y) {
  Costmap2D::updateOrigin(new_origin_x, new_origin_y);

  active_indices_.clear();
  const size_t total = static_cast<size_t>(size_x_) * size_y_;
  for (size_t idx = 0; idx < total; ++idx) {
    if (costmap_[idx] != nav2_costmap_2d::NO_INFORMATION) {
      active_indices_.push_back(static_cast<uint32_t>(idx));
    }
  }
}

void RogTerrainLayer::reset() {
  std::lock_guard<std::mutex> lock(mutex_);
  const size_t total = static_cast<size_t>(size_x_) * size_y_;
  for (const uint32_t idx : active_indices_) {
    if (idx < total) {
      unsigned int mx, my;
      indexToCells(idx, mx, my);
      double wx, wy;
      mapToWorld(mx, my, wx, wy);
      addExtraBounds(wx, wy, wx, wy);
      costmap_[idx] = nav2_costmap_2d::NO_INFORMATION;
    }
  }
  active_indices_.clear();
  latest_grid_.reset();
  last_applied_grid_.reset();
  last_msg_time_ns_ = -1;
  last_applied_ns_ = -1;
  current_ = !enabled_;
}

void RogTerrainLayer::clearArea(int start_x, int start_y, int end_x, int end_y,
                                bool invert) {
  std::lock_guard<std::mutex> lock(mutex_);
  const size_t total = static_cast<size_t>(size_x_) * size_y_;
  size_t write = 0;
  for (size_t k = 0; k < active_indices_.size(); ++k) {
    const uint32_t idx = active_indices_[k];
    if (idx >= total) {
      continue;
    }
    unsigned int mx, my;
    indexToCells(idx, mx, my);
    const int imx = static_cast<int>(mx);
    const int imy = static_cast<int>(my);
    const bool in_box =
        (imx >= start_x && imx < end_x && imy >= start_y && imy < end_y);
    const bool should_clear = invert ? !in_box : in_box;
    if (should_clear) {
      costmap_[idx] = nav2_costmap_2d::NO_INFORMATION;
      double wx, wy;
      mapToWorld(mx, my, wx, wy);
      addExtraBounds(wx, wy, wx, wy);
    } else {
      active_indices_[write++] = idx;
    }
  }
  active_indices_.resize(write);
}

void RogTerrainLayer::gridCallback(
    const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
  // An unusable grid must not replace a good snapshot or renew its timeout.
  if (!enabled_ || !msg || msg->header.frame_id.empty() ||
      msg->header.stamp.sec < 0 || !(msg->info.resolution > 0) ||
      !std::isfinite(msg->info.resolution) || msg->data.empty() ||
      msg->data.size() !=
          static_cast<size_t>(msg->info.width) * msg->info.height) {
    return;
  }

  const int64_t now_ns = clock_->now().nanoseconds();
  std::lock_guard<std::mutex> lock(mutex_);
  latest_grid_ = msg;
  last_msg_time_ns_ = now_ns;
}

void RogTerrainLayer::clearActiveCells(double *min_x, double *min_y,
                                       double *max_x, double *max_y) {
  const size_t total = static_cast<size_t>(size_x_) * size_y_;
  for (const uint32_t idx : active_indices_) {
    if (idx < total) {
      if (costmap_[idx] != nav2_costmap_2d::NO_INFORMATION) {
        costmap_[idx] = nav2_costmap_2d::NO_INFORMATION;
        unsigned int mx, my;
        indexToCells(idx, mx, my);
        double wx, wy;
        mapToWorld(mx, my, wx, wy);
        touch(wx, wy, min_x, min_y, max_x, max_y);
      }
    }
  }
  active_indices_.clear();
}

void RogTerrainLayer::updateBounds(double robot_x, double robot_y,
                                   double robot_yaw, double *min_x,
                                   double *min_y, double *max_x,
                                   double *max_y) {
  if (!enabled_) {
    return;
  }

  nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid;
  int64_t msg_time_ns = -1;
  int64_t applied_time_ns = -1;
  bool force_restamp = false;

  {
    std::lock_guard<std::mutex> lock(mutex_);

    // Include any bounds queued by clearArea() / reset().
    useExtraBounds(min_x, min_y, max_x, max_y);

    // Sync rolling-window origin with master grid.
    if (layered_costmap_->isRolling()) {
      const auto *master = layered_costmap_->getCostmap();
      const double new_ox = master->getOriginX();
      const double new_oy = master->getOriginY();
      if (std::abs(new_ox - origin_x_) > 1e-6 ||
          std::abs(new_oy - origin_y_) > 1e-6) {
        updateOrigin(new_ox, new_oy);
        touch(origin_x_, origin_y_, min_x, min_y, max_x, max_y);
        touch(origin_x_ + getSizeInMetersX(), origin_y_ + getSizeInMetersY(),
              min_x, min_y, max_x, max_y);
        force_restamp = true;
      }
    }

    grid = latest_grid_;
    msg_time_ns = last_msg_time_ns_;
    applied_time_ns = last_applied_ns_;
  }

  // Check observation_timeout_ freshness against both reception and last
  // successful application (clears frozen snapshots if TF fails continuously).
  const int64_t now_ns = clock_->now().nanoseconds();
  const int64_t timeout_ns = static_cast<int64_t>(observation_timeout_ * 1e9);
  // Receiving an old snapshot repeatedly must not renew its lifetime.
  // A zero header stamp has no source clock; use reception time only.
  const int64_t stamp_ns =
      grid ? rclcpp::Time(grid->header.stamp).nanoseconds() : 0;
  auto expired = [&](int64_t time) {
    return time < 0 || now_ns < time ||
           (timeout_ns > 0 && now_ns - time > timeout_ns);
  };
  const bool msg_stale =
      expired(msg_time_ns) ||
      (stamp_ns > 0 && timeout_ns > 0 && now_ns - stamp_ns > timeout_ns);
  // No successful application yet (or after clearing a stale snapshot)
  // is never current. Only a successful transform can restore readiness.
  const bool apply_stale = expired(applied_time_ns);

  if (!grid || msg_stale) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!active_indices_.empty()) {
      clearActiveCells(min_x, min_y, max_x, max_y);
    }
    last_applied_grid_.reset();
    last_applied_ns_ = -1;
    current_ = false;
    return;
  }

  current_ = !apply_stale;

  // Check whether we need to re-stamp (new snapshot arrived or rolling window
  // shifted).
  bool need_stamp = force_restamp;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (grid != last_applied_grid_) {
      need_stamp = true;
    }
  }

  if (need_stamp) {
    // Resolve single rigid transform grid_frame -> global_frame outside mutex_.
    tf2::Transform tf_to_global;
    tf_to_global.setIdentity();
    bool tf_ok = true;

    if (grid->header.frame_id != global_frame_) {
      if (!tf_) {
        tf_ok = false;
      } else {
        try {
          auto tf_msg = tf_->lookupTransform(
              global_frame_, grid->header.frame_id, grid->header.stamp,
              tf2::durationFromSec(0.0));
          tf2::fromMsg(tf_msg.transform, tf_to_global);
        } catch (const tf2::TransformException &) {
          try {
            auto tf_msg = tf_->lookupTransform(
                global_frame_, grid->header.frame_id, tf2::TimePointZero);
            const int64_t tf_ns =
                rclcpp::Time(tf_msg.header.stamp).nanoseconds();
            const int64_t grid_ns =
                rclcpp::Time(grid->header.stamp).nanoseconds();
            const double dt =
                std::abs(static_cast<double>(tf_ns - grid_ns)) * 1e-9;
            // Allow static transforms (tf_ns == 0) or latest TF within
            // transform_tolerance_ of grid stamp.
            if (tf_ns == 0 || grid_ns == 0 || dt <= transform_tolerance_) {
              tf2::fromMsg(tf_msg.transform, tf_to_global);
            } else {
              tf_ok = false;
              RCLCPP_WARN_THROTTLE(
                  logger_, *clock_, 2000,
                  "RogTerrainLayer: TF %s -> %s skew %.3fs > tolerance %.3fs; "
                  "keeping previous snapshot",
                  grid->header.frame_id.c_str(), global_frame_.c_str(), dt,
                  transform_tolerance_);
            }
          } catch (const tf2::TransformException &ex) {
            tf_ok = false;
            RCLCPP_WARN_THROTTLE(
                logger_, *clock_, 2000,
                "RogTerrainLayer: TF lookup %s -> %s failed: %s",
                grid->header.frame_id.c_str(), global_frame_.c_str(),
                ex.what());
          }
        }
      }
    }

    if (tf_ok) {
      tf2::Transform grid_origin_tf;
      tf2::fromMsg(grid->info.origin, grid_origin_tf);
      const tf2::Transform total_tf = tf_to_global * grid_origin_tf;

      const tf2::Vector3 origin_w = total_tf.getOrigin();
      const tf2::Matrix3x3 rot(total_tf.getRotation());
      const double gres = static_cast<double>(grid->info.resolution);
      const double step_xx = rot[0][0] * gres;
      const double step_yx = rot[1][0] * gres;
      const double step_xy = rot[0][1] * gres;
      const double step_yy = rot[1][1] * gres;

      const unsigned int gw = grid->info.width;
      const unsigned int gh = grid->info.height;
      const auto &gdata = grid->data;
      const double max_range_sq = max_data_range_ * max_data_range_;

      std::lock_guard<std::mutex> lock(mutex_);
      // A reset may have invalidated the snapshot during TF lookup.
      if (!latest_grid_)
        return;
      // Atomically clear previous snapshot cells back to NO_INFORMATION.
      clearActiveCells(min_x, min_y, max_x, max_y);

      const size_t total = static_cast<size_t>(size_x_) * size_y_;
      if (total > 0 && gdata.size() == static_cast<size_t>(gw) * gh) {
        const double half_xx = 0.5 * step_xx;
        const double half_yx = 0.5 * step_yx;
        const double half_xy = 0.5 * step_xy;
        const double half_yy = 0.5 * step_yy;

        for (unsigned int gy = 0; gy < gh; ++gy) {
          const size_t row_off = static_cast<size_t>(gy) * gw;
          const double row_wx = origin_w.x() +
                                static_cast<double>(gy) * step_xy + half_xy +
                                half_xx;
          const double row_wy = origin_w.y() +
                                static_cast<double>(gy) * step_yy + half_yy +
                                half_yx;

          for (unsigned int gx = 0; gx < gw; ++gx) {
            const int8_t val = gdata[row_off + gx];
            if (val <= 0) {
              continue;
            }

            const double wx = row_wx + static_cast<double>(gx) * step_xx;
            const double wy = row_wy + static_cast<double>(gx) * step_yx;

            if (max_data_range_ > 0.0) {
              const double dx = wx - robot_x;
              const double dy = wy - robot_y;
              if (dx * dx + dy * dy > max_range_sq) {
                continue;
              }
            }

            unsigned int mx, my;
            if (!worldToMap(wx, wy, mx, my)) {
              continue;
            }

            const uint32_t idx = getIndex(mx, my);
            const unsigned char mapped = mapOccupancyToCost(val);
            const unsigned char prev = costmap_[idx];
            if (prev == nav2_costmap_2d::NO_INFORMATION) {
              costmap_[idx] = mapped;
              active_indices_.push_back(idx);
              double cw_x, cw_y;
              mapToWorld(mx, my, cw_x, cw_y);
              touch(cw_x, cw_y, min_x, min_y, max_x, max_y);
            } else if (mapped > prev) {
              costmap_[idx] = mapped;
            }
          }
        }
      }

      last_applied_grid_ = grid;
      last_applied_ns_ = now_ns;
      current_ = true;
    } else if (apply_stale) {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!active_indices_.empty()) {
        clearActiveCells(min_x, min_y, max_x, max_y);
      }
      last_applied_grid_.reset();
      last_applied_ns_ = -1;
      current_ = false;
    }
  }

  // Clear robot footprint ONLY on this layer (NO_INFORMATION), never on
  // master_grid, so static_layer obstacles are never erased.
  if (footprint_clearing_enabled_) {
    std::lock_guard<std::mutex> lock(mutex_);
    const size_t total = static_cast<size_t>(size_x_) * size_y_;
    if (total > 0 && !active_indices_.empty()) {
      nav2_costmap_2d::transformFootprint(
          robot_x, robot_y, robot_yaw, getFootprint(), transformed_footprint_);
      std::vector<nav2_costmap_2d::MapLocation> map_polygon;
      map_polygon.reserve(transformed_footprint_.size());
      for (const auto &pt : transformed_footprint_) {
        int mx_i, my_i;
        worldToMapEnforceBounds(pt.x, pt.y, mx_i, my_i);
        map_polygon.push_back(
            {static_cast<unsigned int>(mx_i), static_cast<unsigned int>(my_i)});
      }
      std::vector<nav2_costmap_2d::MapLocation> polygon_cells;
      convexFillCells(map_polygon, polygon_cells);
      bool cleared_any = false;
      for (const auto &cell : polygon_cells) {
        const uint32_t idx = getIndex(cell.x, cell.y);
        if (idx < total && costmap_[idx] != nav2_costmap_2d::NO_INFORMATION) {
          costmap_[idx] = nav2_costmap_2d::NO_INFORMATION;
          cleared_any = true;
          double wx, wy;
          mapToWorld(cell.x, cell.y, wx, wy);
          touch(wx, wy, min_x, min_y, max_x, max_y);
        }
      }
      if (cleared_any) {
        size_t write = 0;
        for (size_t k = 0; k < active_indices_.size(); ++k) {
          const uint32_t idx = active_indices_[k];
          if (idx < total && costmap_[idx] != nav2_costmap_2d::NO_INFORMATION) {
            active_indices_[write++] = idx;
          }
        }
        active_indices_.resize(write);
      }
    }
  }
}

void RogTerrainLayer::updateCosts(nav2_costmap_2d::Costmap2D &master_grid,
                                  int min_i, int min_j, int max_i, int max_j) {
  if (!enabled_) {
    return;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  updateWithMax(master_grid, min_i, min_j, max_i, max_j);
}

} // namespace nav2_rog_terrain_costmap_plugin

PLUGINLIB_EXPORT_CLASS(nav2_rog_terrain_costmap_plugin::RogTerrainLayer,
                       nav2_costmap_2d::Layer)
