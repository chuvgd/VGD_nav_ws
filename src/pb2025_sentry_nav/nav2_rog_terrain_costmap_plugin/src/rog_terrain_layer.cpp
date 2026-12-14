#include "nav2_rog_terrain_costmap_plugin/rog_terrain_layer.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "pluginlib/class_list_macros.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/LinearMath/Transform.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace nav2_rog_terrain_costmap_plugin {

namespace {
inline WorldKey packXY(int32_t xi, int32_t yi) {
  return (static_cast<uint64_t>(static_cast<uint32_t>(xi)) << 32) |
         static_cast<uint64_t>(static_cast<uint32_t>(yi));
}

inline int32_t unpackX(WorldKey k) { return static_cast<int32_t>(k >> 32); }

inline int32_t unpackY(WorldKey k) {
  return static_cast<int32_t>(k & 0xffffffffULL);
}
} // namespace

RogTerrainLayer::RogTerrainLayer() = default;

RogTerrainLayer::~RogTerrainLayer() {
  ground_sub_.reset();
  obstacle_sub_.reset();
  overhead_sub_.reset();
}

void RogTerrainLayer::onInitialize() {
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("RogTerrainLayer: node expired");
  }

  declareParameter("ground_points_topic", rclcpp::ParameterValue(std::string(
                                              "rog_terrain/ground_points")));
  declareParameter(
      "obstacle_points_topic",
      rclcpp::ParameterValue(std::string("rog_terrain/obstacle_points")));
  declareParameter(
      "overhead_points_topic",
      rclcpp::ParameterValue(std::string("rog_terrain/overhead_points")));
  declareParameter("tf_timeout", rclcpp::ParameterValue(0.1));
  declareParameter("max_data_range", rclcpp::ParameterValue(12.0));
  declareParameter("hit_inc", rclcpp::ParameterValue(5.0));
  declareParameter("decay_rate", rclcpp::ParameterValue(0.75));
  declareParameter("occ_thresh", rclcpp::ParameterValue(3.0));
  declareParameter("max_score", rclcpp::ParameterValue(20.0));
  declareParameter("footprint_clearing_enabled", rclcpp::ParameterValue(true));

  node->get_parameter(name_ + ".ground_points_topic", ground_topic_);
  node->get_parameter(name_ + ".obstacle_points_topic", obstacle_topic_);
  node->get_parameter(name_ + ".overhead_points_topic", overhead_topic_);
  node->get_parameter(name_ + ".tf_timeout", tf_timeout_);
  node->get_parameter(name_ + ".max_data_range", max_data_range_);

  double tmp = 0.0;
  node->get_parameter(name_ + ".hit_inc", tmp);
  hit_inc_ = static_cast<float>(tmp);
  node->get_parameter(name_ + ".decay_rate", tmp);
  decay_rate_ = static_cast<float>(tmp);
  node->get_parameter(name_ + ".occ_thresh", tmp);
  occ_thresh_ = static_cast<float>(tmp);
  node->get_parameter(name_ + ".max_score", tmp);
  max_score_ = static_cast<float>(tmp);
  node->get_parameter(name_ + ".footprint_clearing_enabled",
                      footprint_clearing_enabled_);

  global_frame_ = layered_costmap_->getGlobalFrameID();
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  matchSize();
  enabled_ = true;
  current_ = true;

  RCLCPP_INFO(node->get_logger(),
              "RogTerrainLayer (Costmap Adapter) initialized: global=%s "
              "ground=%s obstacle=%s overhead=%s",
              global_frame_.c_str(), ground_topic_.c_str(),
              obstacle_topic_.c_str(), overhead_topic_.c_str());
}

void RogTerrainLayer::activate() {
  auto node = node_.lock();
  if (!node)
    return;

  ground_sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
      ground_topic_, rclcpp::SensorDataQoS(),
      std::bind(&RogTerrainLayer::groundCallback, this, std::placeholders::_1));
  obstacle_sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
      obstacle_topic_, rclcpp::SensorDataQoS(),
      std::bind(&RogTerrainLayer::obstacleCallback, this,
                std::placeholders::_1));
  overhead_sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
      overhead_topic_, rclcpp::SensorDataQoS(),
      std::bind(&RogTerrainLayer::overheadCallback, this,
                std::placeholders::_1));
}

void RogTerrainLayer::deactivate() {
  ground_sub_.reset();
  obstacle_sub_.reset();
  overhead_sub_.reset();
}

void RogTerrainLayer::reset() {
  std::lock_guard<std::mutex> lock(mutex_);
  cells_.clear();
  current_ = true;
}

void RogTerrainLayer::groundCallback(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
  ingestCloud(msg, 0);
}

void RogTerrainLayer::obstacleCallback(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
  ingestCloud(msg, 1);
}

void RogTerrainLayer::overheadCallback(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
  ingestCloud(msg, 2);
}

void RogTerrainLayer::ingestCloud(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg, int kind) {
  if (!msg || msg->data.empty() || msg->point_step == 0) {
    return;
  }

  tf2::Transform tf_to_global;
  tf_to_global.setIdentity();
  if (msg->header.frame_id != global_frame_) {
    try {
      auto tf_msg = tf_buffer_->lookupTransform(
          global_frame_, msg->header.frame_id, msg->header.stamp,
          tf2::durationFromSec(tf_timeout_));
      tf2::fromMsg(tf_msg.transform, tf_to_global);
    } catch (const tf2::TransformException &) {
      try {
        auto tf_msg = tf_buffer_->lookupTransform(
            global_frame_, msg->header.frame_id, tf2::TimePointZero);
        tf2::fromMsg(tf_msg.transform, tf_to_global);
      } catch (const tf2::TransformException &) {
        return;
      }
    }
  }

  const double res = getResolution();
  std::lock_guard<std::mutex> lock(mutex_);

  sensor_msgs::PointCloud2ConstIterator<float> ix(*msg, "x"), iy(*msg, "y"),
      iz(*msg, "z");
  for (; ix != ix.end(); ++ix, ++iy, ++iz) {
    if (!std::isfinite(*ix) || !std::isfinite(*iy) || !std::isfinite(*iz))
      continue;
    const tf2::Vector3 gp = tf_to_global(tf2::Vector3(*ix, *iy, *iz));
    const int32_t xi = static_cast<int32_t>(std::floor(gp.x() / res));
    const int32_t yi = static_cast<int32_t>(std::floor(gp.y() / res));
    auto &cell = cells_[packXY(xi, yi)];
    if (kind == 0) {
      cell.ground_score = std::min(max_score_, cell.ground_score + hit_inc_);
    } else if (kind == 1) {
      cell.obstacle_score =
          std::min(max_score_, cell.obstacle_score + hit_inc_);
    } else {
      cell.overhead_score =
          std::min(max_score_, cell.overhead_score + hit_inc_);
    }
  }
  has_new_data_ = true;
}

void RogTerrainLayer::updateBounds(double robot_x, double robot_y,
                                   double robot_yaw, double *min_x,
                                   double *min_y, double *max_x,
                                   double *max_y) {
  std::lock_guard<std::mutex> lock(mutex_);

  if (footprint_clearing_enabled_) {
    nav2_costmap_2d::transformFootprint(robot_x, robot_y, robot_yaw,
                                        getFootprint(), transformed_footprint_);
    for (const auto &pt : transformed_footprint_) {
      touch(pt.x, pt.y, min_x, min_y, max_x, max_y);
    }
  }

  const double res = getResolution();
  const double max_range_sq = max_data_range_ * max_data_range_;
  const bool decay_now = has_new_data_;
  has_new_data_ = false;

  const nav2_costmap_2d::Costmap2D *master = layered_costmap_->getCostmap();
  const double win_ox = master->getOriginX();
  const double win_oy = master->getOriginY();
  const double win_mx = win_ox + master->getSizeInMetersX();
  const double win_my = win_oy + master->getSizeInMetersY();

  double lmin_x = std::numeric_limits<double>::max();
  double lmin_y = std::numeric_limits<double>::max();
  double lmax_x = std::numeric_limits<double>::lowest();
  double lmax_y = std::numeric_limits<double>::lowest();
  auto expand = [&](double x, double y) {
    lmin_x = std::min(lmin_x, x);
    lmax_x = std::max(lmax_x, x);
    lmin_y = std::min(lmin_y, y);
    lmax_y = std::max(lmax_y, y);
  };

  for (auto it = cells_.begin(); it != cells_.end();) {
    auto &cell = it->second;
    const double wx = (static_cast<double>(unpackX(it->first)) + 0.5) * res;
    const double wy = (static_cast<double>(unpackY(it->first)) + 0.5) * res;

    const double dx = wx - robot_x;
    const double dy = wy - robot_y;
    if ((max_data_range_ > 0.0 && dx * dx + dy * dy > max_range_sq) ||
        wx < win_ox || wx > win_mx || wy < win_oy || wy > win_my) {
      expand(wx, wy);
      it = cells_.erase(it);
      continue;
    }

    if (decay_now) {
      cell.ground_score *= decay_rate_;
      cell.obstacle_score *= decay_rate_;
      cell.overhead_score *= decay_rate_;
      if (cell.ground_score < 0.05f && cell.obstacle_score < 0.05f &&
          cell.overhead_score < 0.05f) {
        expand(wx, wy);
        it = cells_.erase(it);
        continue;
      }
    }

    if (cell.obstacle_score >= occ_thresh_ &&
        cell.obstacle_score >= cell.overhead_score) {
      cell.computed_cost = nav2_costmap_2d::LETHAL_OBSTACLE;
      cell.is_overhead_free = false;
    } else if (cell.overhead_score >= occ_thresh_) {
      cell.computed_cost = nav2_costmap_2d::FREE_SPACE;
      cell.is_overhead_free = true;
    } else {
      cell.computed_cost = nav2_costmap_2d::FREE_SPACE;
      cell.is_overhead_free = false;
    }

    expand(wx, wy);
    ++it;
  }

  if (lmin_x <= lmax_x) {
    *min_x = std::min(*min_x, lmin_x);
    *min_y = std::min(*min_y, lmin_y);
    *max_x = std::max(*max_x, lmax_x);
    *max_y = std::max(*max_y, lmax_y);
  }
}

void RogTerrainLayer::updateCosts(nav2_costmap_2d::Costmap2D &master_grid,
                                  int min_i, int min_j, int max_i, int max_j) {
  std::lock_guard<std::mutex> lock(mutex_);
  unsigned char *master_array = master_grid.getCharMap();
  const unsigned int size_x = master_grid.getSizeInCellsX();
  const double res = getResolution();

  for (int j = min_j; j < max_j; ++j) {
    for (int i = min_i; i < max_i; ++i) {
      double wx, wy;
      master_grid.mapToWorld(static_cast<unsigned int>(i),
                             static_cast<unsigned int>(j), wx, wy);
      const int32_t xi = static_cast<int32_t>(std::floor(wx / res));
      const int32_t yi = static_cast<int32_t>(std::floor(wy / res));
      auto it = cells_.find(packXY(xi, yi));
      if (it == cells_.end())
        continue;

      const unsigned char prev = master_array[j * size_x + i];
      const unsigned char next = it->second.computed_cost;
      if (prev == nav2_costmap_2d::NO_INFORMATION ||
          next == nav2_costmap_2d::LETHAL_OBSTACLE ||
          (next == nav2_costmap_2d::FREE_SPACE &&
           it->second.is_overhead_free)) {
        master_array[j * size_x + i] = next;
      }
    }
  }

  if (footprint_clearing_enabled_ && !transformed_footprint_.empty()) {
    master_grid.setConvexPolygonCost(transformed_footprint_,
                                     nav2_costmap_2d::FREE_SPACE);
  }
}

} // namespace nav2_rog_terrain_costmap_plugin

PLUGINLIB_EXPORT_CLASS(nav2_rog_terrain_costmap_plugin::RogTerrainLayer,
                       nav2_costmap_2d::Layer)
