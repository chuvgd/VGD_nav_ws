#include "nav2_ground_consistency_costmap_plugin/ground_consistency_layer.hpp"

#include <algorithm>
#include <limits>
#include <cmath>
#include <string>

#include "pluginlib/class_list_macros.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/convert.h"
#include "tf2/LinearMath/Transform.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/footprint.hpp"

namespace nav2_ground_consistency_costmap_plugin
{

static inline int32_t unpackX(GroundConsistencyLayer::WorldKey k)
{
  return static_cast<int32_t>(static_cast<uint32_t>(k >> 32));
}

static inline int32_t unpackY(GroundConsistencyLayer::WorldKey k)
{
  return static_cast<int32_t>(static_cast<uint32_t>(k & 0xFFFFFFFFu));
}

static bool lookupTF(
  const std::shared_ptr<tf2_ros::Buffer> & buffer,
  const std::string & target_frame,
  const std::string & source_frame,
  const rclcpp::Time & stamp,
  double timeout_sec,
  geometry_msgs::msg::TransformStamped & out_tf)
{
  try {
    out_tf = buffer->lookupTransform(
      target_frame, source_frame, stamp,
      rclcpp::Duration::from_seconds(timeout_sec));
    return true;
  } catch (const tf2::TransformException &) {
    return false;
  }
}

GroundConsistencyLayer::GroundConsistencyLayer()
{
  costmap_ = nullptr;
}

void GroundConsistencyLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("GroundConsistencyLayer: node expired");
  }

  // Parameters
  declareParameter("ground_points_topic", rclcpp::ParameterValue(std::string("/ground_points")));
  declareParameter("nonground_points_topic", rclcpp::ParameterValue(std::string("/nonground_points")));
  declareParameter("tf_timeout", rclcpp::ParameterValue(0.1));
  declareParameter("ground_inc", rclcpp::ParameterValue(1.0));
  declareParameter("nonground_inc", rclcpp::ParameterValue(1.5));
  declareParameter("ground_decay", rclcpp::ParameterValue(0.80));
  declareParameter("nonground_decay", rclcpp::ParameterValue(0.93));
  declareParameter("ray_miss_decay", rclcpp::ParameterValue(0.65));
  declareParameter("nonground_occ_thresh", rclcpp::ParameterValue(6.0));
  declareParameter("nonground_prob_thresh", rclcpp::ParameterValue(0.750));
  declareParameter("nonground_free_thresh", rclcpp::ParameterValue(3.0));
  declareParameter("nonground_free_prob_thresh", rclcpp::ParameterValue(0.50));
  declareParameter("min_obstacle_hold_sec", rclcpp::ParameterValue(0.45));
  declareParameter("max_score", rclcpp::ParameterValue(5000.0));
  declareParameter("min_clearance", rclcpp::ParameterValue(0.1));
  declareParameter("robot_height", rclcpp::ParameterValue(1.2));
  declareParameter("max_drop_height", rclcpp::ParameterValue(0.12));
  declareParameter("footprint_clearing_enabled", rclcpp::ParameterValue(true));
  declareParameter("enable_kpi_logging", rclcpp::ParameterValue(false));
  declareParameter("max_data_range", rclcpp::ParameterValue(50.0));
  declareParameter("maximum_height_filter", rclcpp::ParameterValue(std::numeric_limits<double>::max()));
  declareParameter("discretize_costs", rclcpp::ParameterValue(true));
  declareParameter("ground_neighbor_search_cells", rclcpp::ParameterValue(0));

  node->get_parameter(name_ + ".ground_points_topic", ground_topic_);
  node->get_parameter(name_ + ".nonground_points_topic", nonground_topic_);
  node->get_parameter(name_ + ".tf_timeout", tf_timeout_);

  auto getFloatParam = [&](const std::string & param, float & out) {
    double tmp;
    node->get_parameter(param, tmp);
    out = static_cast<float>(tmp);
  };

  getFloatParam(name_ + ".ground_inc", ground_inc_);
  getFloatParam(name_ + ".nonground_inc", nonground_inc_);
  getFloatParam(name_ + ".ground_decay", ground_decay_);
  getFloatParam(name_ + ".nonground_decay", nonground_decay_);
  getFloatParam(name_ + ".ray_miss_decay", ray_miss_decay_);
  getFloatParam(name_ + ".nonground_occ_thresh", nonground_occ_thresh_);
  getFloatParam(name_ + ".nonground_prob_thresh", nonground_prob_thresh_);
  getFloatParam(name_ + ".nonground_free_thresh", nonground_free_thresh_);
  getFloatParam(name_ + ".nonground_free_prob_thresh", nonground_free_prob_thresh_);
  node->get_parameter(name_ + ".min_obstacle_hold_sec", min_obstacle_hold_sec_);

  node->get_parameter(name_ + ".max_score", max_score_);
  node->get_parameter(name_ + ".min_clearance", min_clearance_);
  node->get_parameter(name_ + ".robot_height", robot_height_);
  node->get_parameter(name_ + ".max_drop_height", max_drop_height_);
  node->get_parameter(name_ + ".footprint_clearing_enabled", footprint_clearing_enabled_);
  node->get_parameter(name_ + ".enable_kpi_logging", kpi_enabled_);
  node->get_parameter(name_ + ".max_data_range", max_data_range_);
  node->get_parameter(name_ + ".maximum_height_filter", maximum_height_filter_);
  node->get_parameter(name_ + ".discretize_costs", discretize_costs_);
  node->get_parameter(name_ + ".ground_neighbor_search_cells", ground_neighbor_search_cells_);

  global_frame_ = layered_costmap_->getGlobalFrameID();

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  matchSize();

  RCLCPP_INFO(node->get_logger(), 
    "GroundConsistencyLayer initialized. global_frame=%s, "
    "ground_topic=%s, nonground_topic=%s, enable_kpi=%s, "
    "maximum_height_filter=%.2f m",
    global_frame_.c_str(), ground_topic_.c_str(), nonground_topic_.c_str(),
    kpi_enabled_ ? "true" : "false", maximum_height_filter_);

  // Initialize KPI tracking
  if (kpi_enabled_) {
    std::string kpi_file = "/tmp/costmap_kpi_" + name_ + ".csv";
    kpi_tracker_ = std::make_unique<KPITracker>(kpi_file);
    RCLCPP_INFO(node->get_logger(),
      "KPI logging enabled. Output: %s", kpi_file.c_str());
  }

  enabled_ = true;
  current_ = true;
}

void GroundConsistencyLayer::activate()
{
  auto node = node_.lock();
  if (!node) {
    RCLCPP_ERROR(rclcpp::get_logger("nav2_costmap_2d"),
      "GroundConsistencyLayer::activate() - node expired");
    return;
  }

  auto qos = rclcpp::SensorDataQoS();
  ground_sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
    ground_topic_, qos,
    std::bind(&GroundConsistencyLayer::groundCloudCallback, this, std::placeholders::_1));

  nonground_sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
    nonground_topic_, qos,
    std::bind(&GroundConsistencyLayer::nongroundCloudCallback, this, std::placeholders::_1));

  RCLCPP_INFO(node->get_logger(),
    "GroundConsistencyLayer activated. Subscribed to %s and %s",
    ground_topic_.c_str(), nonground_topic_.c_str());
}

void GroundConsistencyLayer::deactivate()
{
  auto node = node_.lock();
  if (!node) {
    RCLCPP_ERROR(rclcpp::get_logger("nav2_costmap_2d"),
      "GroundConsistencyLayer::deactivate() - node expired");
    return;
  }

  // Reset subscriptions (destroys them)
  ground_sub_ = nullptr;
  nonground_sub_ = nullptr;

  RCLCPP_INFO(node->get_logger(),
    "GroundConsistencyLayer deactivated. Unsubscribed from ground/nonground topics");
}


void GroundConsistencyLayer::matchSize()
{
  nav2_costmap_2d::Costmap2D * master = layered_costmap_->getCostmap();
  resizeMap(master->getSizeInCellsX(), master->getSizeInCellsY(), master->getResolution(),
            master->getOriginX(), master->getOriginY());
  cells_.reserve(master->getSizeInCellsX() * master->getSizeInCellsY());
}

void GroundConsistencyLayer::reset()
{
  std::lock_guard<std::mutex> lock(mutex_);
  cells_.clear();
  have_new_ground_ = false;
  have_new_nonground_ = false;
}

void GroundConsistencyLayer::updateBounds(
  double robot_x, double robot_y, double robot_yaw,
  double * min_x, double * min_y,
  double * max_x, double * max_y)
{
  // Start cycle timer
  if (kpi_enabled_) {
    kpi_tracker_->startTimer();
  }

  std::lock_guard<std::mutex> lock(mutex_);

  cells_updated_this_cycle_ = 0;
  cells_decayed_this_cycle_ = 0;
  ground_points_this_cycle_ = 0;
  nonground_points_this_cycle_ = 0;

  // Transform footprint and update bounds to include it
  updateFootprint(robot_x, robot_y, robot_yaw, min_x, min_y, max_x, max_y);

  // Clear footprint evidence
  if (footprint_clearing_enabled_ && !transformed_footprint_.empty()) {
    const double fp_res = getResolution();
    // Compute footprint bounding box in cell coordinates
    double fp_min_x = std::numeric_limits<double>::max();
    double fp_min_y = std::numeric_limits<double>::max();
    double fp_max_x = std::numeric_limits<double>::lowest();
    double fp_max_y = std::numeric_limits<double>::lowest();
    for (const auto & pt : transformed_footprint_) {
      fp_min_x = std::min(fp_min_x, pt.x);
      fp_min_y = std::min(fp_min_y, pt.y);
      fp_max_x = std::max(fp_max_x, pt.x);
      fp_max_y = std::max(fp_max_y, pt.y);
    }
    const int32_t min_xi = static_cast<int32_t>(std::floor(fp_min_x / fp_res));
    const int32_t min_yi = static_cast<int32_t>(std::floor(fp_min_y / fp_res));
    const int32_t max_xi = static_cast<int32_t>(std::floor(fp_max_x / fp_res));
    const int32_t max_yi = static_cast<int32_t>(std::floor(fp_max_y / fp_res));
    const size_t n = transformed_footprint_.size();

    for (int32_t xi = min_xi; xi <= max_xi; ++xi) {
      for (int32_t yi = min_yi; yi <= max_yi; ++yi) {
        double px = (static_cast<double>(xi) + 0.5) * fp_res;
        double py = (static_cast<double>(yi) + 0.5) * fp_res;

        // Point-in-polygon test (ray casting)
        bool inside = false;
        for (size_t i = 0, j = n - 1; i < n; j = i++) {
          const auto & a = transformed_footprint_[i];
          const auto & b = transformed_footprint_[j];
          if ((a.y > py) != (b.y > py) &&
              px < (b.x - a.x) * (py - a.y) / (b.y - a.y) + a.x) {
            inside = !inside;
          }
        }
        if (inside) {
          cells_.erase(packXY(xi, yi));
        }
      }
    }
  }

  // Single pass: integrate frame counts, decay, compute costs, cull, compute bounds
  const float eps = 1e-5f;
  const double max_range_sq = max_data_range_ * max_data_range_;
  const bool use_range_limit = max_data_range_ > 0.0;
  const double res = getResolution();
  const bool have_new_ground = have_new_ground_;
  const bool have_new_nonground = have_new_nonground_;
  have_new_ground_ = false;
  have_new_nonground_ = false;

  // Rolling window bounds for culling cells outside the costmap
  const nav2_costmap_2d::Costmap2D * master = layered_costmap_->getCostmap();
  double win_origin_x = master->getOriginX();
  double win_origin_y = master->getOriginY();
  double win_max_x = win_origin_x + master->getSizeInMetersX();
  double win_max_y = win_origin_y + master->getSizeInMetersY();

  double local_min_x = std::numeric_limits<double>::max();
  double local_min_y = std::numeric_limits<double>::max();
  double local_max_x = std::numeric_limits<double>::lowest();
  double local_max_y = std::numeric_limits<double>::lowest();
  auto expandBounds = [&](double x, double y) {
    local_min_x = std::min(local_min_x, x);
    local_max_x = std::max(local_max_x, x);
    local_min_y = std::min(local_min_y, y);
    local_max_y = std::max(local_max_y, y);
  };

  int64_t now_ns = 0;
  if (auto node = node_.lock()) {
    now_ns = node->get_clock()->now().nanoseconds();
  }
  const int64_t min_hold_ns = static_cast<int64_t>(std::max(0.0, min_obstacle_hold_sec_) * 1e9);

  size_t total_ground_cells = 0;
  size_t total_nonground_cells = 0;
  std::vector<WorldKey> overhead_free_keys;

  for (auto it = cells_.begin(); it != cells_.end(); ) {
    auto & cell = it->second;
    int32_t xi = unpackX(it->first);
    int32_t yi = unpackY(it->first);
    double wx = (static_cast<double>(xi) + 0.5) * res;
    double wy = (static_cast<double>(yi) + 0.5) * res;

    // Cull cells beyond max_data_range from robot
    if (use_range_limit) {
      double dx = wx - robot_x;
      double dy = wy - robot_y;
      if (dx * dx + dy * dy > max_range_sq) {
        expandBounds(wx, wy);
        it = cells_.erase(it);
        continue;
      }
    }

    // Cull cells outside the rolling costmap window
    if (wx < win_origin_x || wx > win_max_x || wy < win_origin_y || wy > win_max_y) {
      expandBounds(wx, wy);
      it = cells_.erase(it);
      continue;
    }

    const bool had_nonground_hit = (cell.nonground_count_frame > 0u);

    // Integrate frame counts into scores (accumulate)
    if (cell.ground_count_frame > 0) {
      ground_points_this_cycle_ += cell.ground_count_frame;
      double new_score = cell.ground_count_frame * ground_inc_;
      cell.ground_score = static_cast<float>(
        std::min<double>(max_score_, cell.ground_score + new_score));
      cell.ground_count_frame = 0;
    }
    if (had_nonground_hit) {
      nonground_points_this_cycle_ += cell.nonground_count_frame;
      double new_score = cell.nonground_count_frame * nonground_inc_;
      cell.nonground_score = static_cast<float>(
        std::min<double>(max_score_, cell.nonground_score + new_score));
      // Refresh persistent heights and decay+accumulate vertical histogram
      cell.obstacle_min_height = cell.obstacle_min_height_frame;
      cell.obstacle_max_height = cell.obstacle_max_height_frame;
      cell.obstacle_min_height_frame = std::numeric_limits<double>::max();
      cell.obstacle_max_height_frame = std::numeric_limits<double>::lowest();
      for (int b = 0; b < CellData::kZHistBins; ++b) {
        const uint16_t decayed = static_cast<uint16_t>(cell.z_hist[b]) / 2u;
        const uint16_t sum = decayed + static_cast<uint16_t>(cell.z_hist_frame[b]);
        cell.z_hist[b] = static_cast<uint8_t>(std::min<uint16_t>(255u, sum));
      }
      cell.z_hist_frame.fill(0);
      cell.nonground_count_frame = 0;
    } else if (cell.ray_cleared_frame && cell.nonground_score > 0.0f) {
      // Per-frame deduplicated 3D-aware raycast miss decay (hit-fast / miss-slow)
      cell.nonground_score *= ray_miss_decay_;
    }
    cell.ray_cleared_frame = false;

    // Decay scores independently when their respective sensor stream is actively providing data
    if (have_new_ground || have_new_nonground) {
      bool decayed = false;
      if (have_new_ground && cell.ground_score > 0.0f) {
        cell.ground_score *= ground_decay_;
        decayed = true;
      }
      if (have_new_nonground && cell.nonground_score > 0.0f) {
        cell.nonground_score *= nonground_decay_;
        decayed = true;
      }
      if (decayed) cells_decayed_this_cycle_++;

      if (cell.ground_score < 1e-3f && cell.nonground_score < 1e-3f) {
        expandBounds(wx, wy);
        it = cells_.erase(it);
        continue;
      }

      if (cell.ground_score < 0.2f) {
        if (cell.ground_score < 1e-3f) {
          cell.ground_score = 0.0f;
        }
        cell.ground_height_count = 0u;
        cell.ground_height_sum = 0.0;
      }
      if (cell.nonground_score < 1e-3f) {
        cell.nonground_score = 0.0f;
        cell.z_hist.fill(0);
        cell.is_occupied = false;
      } else if (!had_nonground_hit && have_new_nonground && cell.nonground_score < nonground_free_thresh_) {
        // Decay stale z_hist bins when a cell has fallen below free threshold without fresh hits
        for (int b = 0; b < CellData::kZHistBins; ++b) {
          cell.z_hist[b] >>= 1;
        }
      }
    }

    // Count for KPI
    if (cell.ground_score > 0.0f) total_ground_cells++;
    if (cell.nonground_score > 0.0f) total_nonground_cells++;

    // Compute cost and store in cell
    float g = cell.ground_score;
    float ng = cell.nonground_score;
    const float denom = ng + g + eps;
    const float p_occ = ng / denom;
    uint8_t cost = static_cast<uint8_t>(std::clamp(p_occ * 252.0f, 0.0f, 252.0f));

    bool make_lethal = false;
    bool make_free = false;
    bool is_overhead_free = false;
    const bool above_occ = (ng >= nonground_occ_thresh_ && p_occ > nonground_prob_thresh_);
    if (above_occ || cell.is_occupied) {
      double ground_avg = 0.0;
      double ground_min = 0.0;
      bool ground_found = false;

      // Tier 1: Local ground data
      if (cell.ground_height_count > 0u) {
        ground_avg = cell.ground_height_sum / static_cast<double>(cell.ground_height_count);
        ground_min = ground_avg;
        ground_found = true;
      }

      // Tier 2: Distance-weighted two-stage neighbor interpolation (keeps ramps accurate)
      if (!ground_found) {
        auto searchRing = [&](int r_inner_excl, int r_outer) {
          double w_sum_z = 0.0;
          double w_sum = 0.0;
          double min_z = std::numeric_limits<double>::max();
          for (int dx = -r_outer; dx <= r_outer; ++dx) {
            for (int dy = -r_outer; dy <= r_outer; ++dy) {
              if (dx == 0 && dy == 0) continue;
              if (r_inner_excl > 0 && std::abs(dx) <= r_inner_excl && std::abs(dy) <= r_inner_excl) {
                continue;
              }
              auto n_it = cells_.find(packXY(xi + dx, yi + dy));
              if (n_it != cells_.end() && n_it->second.ground_height_count > 0u) {
                const double gz = n_it->second.ground_height_sum /
                                  static_cast<double>(n_it->second.ground_height_count);
                const double w = 1.0 / static_cast<double>(dx * dx + dy * dy);
                w_sum_z += w * gz;
                w_sum += w;
                min_z = std::min(min_z, gz);
              }
            }
          }
          if (w_sum > 0.0) {
            ground_avg = w_sum_z / w_sum;
            ground_min = min_z;
            ground_found = true;
          }
        };
        const int r1 = ground_neighbor_search_cells_;
        if (r1 > 0) {
          searchRing(0, r1);
        }
        if (!ground_found) {
          const int r2 = std::max(r1, 12);
          if (r2 > r1) {
            searchRing(r1, r2);
          }
        }
      }

      bool vertical_is_lethal = true;
      // Apply vertical-histogram + height filtering or far-range overhead fallback
      if (ground_found) {
        double step_height = cell.obstacle_min_height - ground_avg;
        double step_height_min = cell.obstacle_min_height - ground_min;
        double obstacle_height = cell.obstacle_max_height - ground_avg;

        const int bin_body_min = std::clamp(
          static_cast<int>(std::floor((ground_avg + min_clearance_ - CellData::kZHistMin) / CellData::kZHistRes)),
          0, CellData::kZHistBins - 1);
        // Ensure the entire bin_body_max lies strictly below ground_avg + robot_height_
        // so overhead tunnel/lintel hits >= robot_height_ never fall into body_band_hits.
        const int bin_body_max = std::clamp(
          static_cast<int>(std::floor((ground_avg + robot_height_ - CellData::kZHistRes - 1e-6 - CellData::kZHistMin) / CellData::kZHistRes)),
          bin_body_min, CellData::kZHistBins - 1);
        uint32_t body_band_hits = 0;
        uint32_t overhead_hits = 0;
        for (int b = bin_body_min; b <= bin_body_max; ++b) {
          body_band_hits += cell.z_hist[b];
        }
        for (int b = std::max(0, bin_body_max + 1); b < CellData::kZHistBins; ++b) {
          overhead_hits += cell.z_hist[b];
        }

        const bool is_drop_off =
          (cell.ground_height_count == 0u) &&
          (cell.obstacle_min_height < std::numeric_limits<double>::max()) &&
          ((ground_avg - cell.obstacle_min_height) > max_drop_height_);

        // A true overhead beam has a clean gap (> robot_height_) from the local floor
        // to its lowest point (step_height_min > robot_height_ protects tunnel ramps
        // where uphill neighbor averaging can bias ground_avg upward).
        const bool clean_overhead_beam =
          (cell.obstacle_min_height < std::numeric_limits<double>::max()) &&
          (step_height > robot_height_ ||
           (cell.ground_height_count == 0u && step_height_min > robot_height_));

        const bool has_body_obstacle =
          clean_overhead_beam ? false :
          (overhead_hits > 0u)
            ? (body_band_hits >= 2u && (body_band_hits * 4u >= overhead_hits))
            : (body_band_hits > 0u);

        if (!has_body_obstacle && !is_drop_off &&
            (overhead_hits > 0u || clean_overhead_beam || obstacle_height < min_clearance_))
        {
          vertical_is_lethal = false;
          if (overhead_hits > 0u || clean_overhead_beam) {
            // Require observed floor within +-0.30 m (+-6 cells) so upper-ring hits on
            // solid static_layer walls do not trigger false overhead clearance while
            // sparse tunnel floor scans reliably clear 250mm beams.
            bool has_near_ground = (cell.ground_height_count > 0u);
            for (int dx = -6; dx <= 6 && !has_near_ground; ++dx) {
              for (int dy = -6; dy <= 6 && !has_near_ground; ++dy) {
                if (dx == 0 && dy == 0) continue;
                auto g_it = cells_.find(packXY(xi + dx, yi + dy));
                if (g_it != cells_.end() && g_it->second.ground_height_count > 0u) {
                  has_near_ground = true;
                }
              }
            }
            is_overhead_free = has_near_ground;
          }
        }
      } else if (has_robot_local_ground_z_ &&
                 cell.obstacle_min_height < std::numeric_limits<double>::max() &&
                 (cell.obstacle_min_height - robot_local_ground_z_) > robot_height_)
      {
        // Far-range overhead beam before local floor hits arrive: if lowest point is strictly
        // above robot_local_ground_z_ + robot_height_, keep FREE instead of false LETHAL.
        vertical_is_lethal = false;
        is_overhead_free = true;
      }

      // Schmitt trigger hysteresis + minimum obstacle hold time
      if (!cell.is_occupied) {
        if (above_occ && vertical_is_lethal) {
          // Only latch hysteresis when ground_found is confirmed; far-range overhead beams
          // with no floor observed yet should not permanently lock as occupied.
          if (ground_found) {
            cell.is_occupied = true;
            cell.last_lethal_ns = now_ns;
          }
          make_lethal = true;
        } else {
          make_free = true;
        }
      } else {
        if (is_overhead_free || (ground_found && !vertical_is_lethal)) {
          cell.is_occupied = false;
          make_free = true;
        } else {
          const bool hold_elapsed = (now_ns == 0) || ((now_ns - cell.last_lethal_ns) >= min_hold_ns);
          const bool below_free =
            (ng < nonground_free_thresh_) || (p_occ < nonground_free_prob_thresh_);
          if (below_free && hold_elapsed) {
            cell.is_occupied = false;
            make_free = true;
          } else {
            if (had_nonground_hit && vertical_is_lethal) {
              cell.last_lethal_ns = now_ns;
            }
            make_lethal = true;
          }
        }
      }
    }

    // Bidirectional ground-step & cliff-edge detection (+-4 cells = +-0.20 m):
    // Requires BOTH cells to have fresh ground confidence (ground_score >= 3.0),
    // |dz| > max(max_drop_height_, 0.16), and steep slope > tan(30 deg) = 0.577,
    // so 14-18 deg tunnel ramps never trigger false obstacles.
    if (!make_lethal && !is_overhead_free &&
        cell.ground_height_count > 0u && cell.ground_score >= 3.0f)
    {
      const double ground_avg_self =
        cell.ground_height_sum / static_cast<double>(cell.ground_height_count);
      const double step_thresh = std::max(max_drop_height_, 0.16);
      bool ground_step_edge = false;
      for (int dx = -4; dx <= 4 && !ground_step_edge; ++dx) {
        for (int dy = -4; dy <= 4 && !ground_step_edge; ++dy) {
          if (dx == 0 && dy == 0) continue;
          auto n_it = cells_.find(packXY(xi + dx, yi + dy));
          if (n_it != cells_.end() &&
              n_it->second.ground_height_count > 0u &&
              n_it->second.ground_score >= 3.0f)
          {
            const double ground_avg_n =
              n_it->second.ground_height_sum / static_cast<double>(n_it->second.ground_height_count);
            const double abs_dz = std::abs(ground_avg_self - ground_avg_n);
            const double dist_xy = std::hypot(static_cast<double>(dx), static_cast<double>(dy)) * res;
            if (abs_dz > step_thresh && dist_xy > 1e-3 && (abs_dz / dist_xy) > 0.577) {
              ground_step_edge = true;
            }
          }
        }
      }
      if (ground_step_edge) {
        make_lethal = true;
      }
    }

    if (make_lethal) {
      cost = nav2_costmap_2d::LETHAL_OBSTACLE;
    } else if (make_free) {
      cost = nav2_costmap_2d::FREE_SPACE;
    }

    // Discretize partial costs to FREE if enabled
    if (discretize_costs_ && 
        cost != nav2_costmap_2d::LETHAL_OBSTACLE && 
        cost != nav2_costmap_2d::FREE_SPACE) {
      cost = nav2_costmap_2d::FREE_SPACE;
    }

    cell.computed_cost = cost;
    cell.is_overhead_free = is_overhead_free;
    if (is_overhead_free) {
      overhead_free_keys.push_back(it->first);
    }

    // Update bounds
    expandBounds(wx, wy);

    ++it;
  }

  // Despeckle isolated single-cell noise: only suppress a LETHAL cell if it has
  // neither another LETHAL neighbor nor supporting nonground evidence (>= 2.0) within +-3 cells (+-0.15 m).
  std::vector<WorldKey> isolated_noise_keys;
  for (const auto & kv : cells_) {
    if (kv.second.computed_cost != nav2_costmap_2d::LETHAL_OBSTACLE) {
      continue;
    }
    const int32_t cxi = unpackX(kv.first);
    const int32_t cyi = unpackY(kv.first);
    bool has_support = false;
    for (int dx = -3; dx <= 3 && !has_support; ++dx) {
      for (int dy = -3; dy <= 3 && !has_support; ++dy) {
        if (dx == 0 && dy == 0) continue;
        auto n_it = cells_.find(packXY(cxi + dx, cyi + dy));
        if (n_it != cells_.end() &&
            (n_it->second.computed_cost == nav2_costmap_2d::LETHAL_OBSTACLE ||
             n_it->second.nonground_score >= 2.0f))
        {
          has_support = true;
        }
      }
    }
    if (!has_support) {
      isolated_noise_keys.push_back(kv.first);
    }
  }
  for (const WorldKey nk : isolated_noise_keys) {
    auto it = cells_.find(nk);
    if (it != cells_.end()) {
      it->second.computed_cost = nav2_costmap_2d::FREE_SPACE;
      it->second.is_occupied = false;
    }
  }

  // Propagate overhead clearance to adjacent confirmed FREE_SPACE floor cells (±0.30 m)
  // so sparse LiDAR hits on a doorway lintel still clear static_layer under the doorway
  // without ever clearing real static_layer walls (which lack local ground_height_count > 0).
  constexpr int kOverheadPropagateRadius = 6;
  for (const WorldKey ok : overhead_free_keys) {
    const int32_t oxi = unpackX(ok);
    const int32_t oyi = unpackY(ok);
    for (int dx = -kOverheadPropagateRadius; dx <= kOverheadPropagateRadius; ++dx) {
      for (int dy = -kOverheadPropagateRadius; dy <= kOverheadPropagateRadius; ++dy) {
        if (dx == 0 && dy == 0) continue;
        auto n_it = cells_.find(packXY(oxi + dx, oyi + dy));
        if (n_it != cells_.end() &&
            n_it->second.computed_cost == nav2_costmap_2d::FREE_SPACE &&
            n_it->second.ground_height_count >= 1u)
        {
          n_it->second.is_overhead_free = true;
        }
      }
    }
  }

  // Store KPI counters for use in updateCosts
  total_ground_cells_ = total_ground_cells;
  total_nonground_cells_ = total_nonground_cells;

  if (local_min_x <= local_max_x) {
    *min_x = std::min(*min_x, local_min_x);
    *min_y = std::min(*min_y, local_min_y);
    *max_x = std::max(*max_x, local_max_x);
    *max_y = std::max(*max_y, local_max_y);
  }
}

void GroundConsistencyLayer::updateFootprint(
  double robot_x, double robot_y, double robot_yaw,
  double * min_x, double * min_y,
  double * max_x, double * max_y)
{
  if (!footprint_clearing_enabled_) {
    return;
  }

  std::vector<geometry_msgs::msg::Point> footprint = getFootprint();

  if (footprint.empty()) {
    auto node = node_.lock();
    if (node) {
      RCLCPP_ERROR(
        node->get_logger(),
        "GroundConsistencyLayer: No footprint configured! "
        "Please set 'footprint' parameter in costmap_2d config. "
        "Skipping footprint clearing.");
    }
    return;
  }

  nav2_costmap_2d::transformFootprint(robot_x, robot_y, robot_yaw, footprint, transformed_footprint_);

  for (unsigned int i = 0; i < transformed_footprint_.size(); ++i) {
    touch(transformed_footprint_[i].x, transformed_footprint_[i].y, min_x, min_y, max_x, max_y);
  }
}

void GroundConsistencyLayer::groundCloudCallback(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  auto node = node_.lock();
  if (!node) return;

  if (!msg || msg->data.empty()) {
    RCLCPP_DEBUG(node->get_logger(),
      "GroundConsistencyLayer: Received empty ground point cloud");
    return;
  }

  if (msg->point_step == 0) {
    RCLCPP_WARN(node->get_logger(),
      "GroundConsistencyLayer: Invalid ground point cloud (point_step=0)");
    return;
  }

  geometry_msgs::msg::TransformStamped tf_stamped;
  if (!lookupTF(tf_buffer_, global_frame_, msg->header.frame_id,
                msg->header.stamp, tf_timeout_, tf_stamped)) {
    RCLCPP_DEBUG(node->get_logger(),
      "GroundConsistencyLayer: TF lookup failed for ground cloud from %s",
      msg->header.frame_id.c_str());
    return;
  }

  tf2::Transform transform;
  tf2::fromMsg(tf_stamped.transform, transform);
  const double res = getResolution();

  try {
    sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");

    std::lock_guard<std::mutex> lock(mutex_);

    const double sx = tf_stamped.transform.translation.x;
    const double sy = tf_stamped.transform.translation.y;
    const double sz = tf_stamped.transform.translation.z;
    const double ray_step = res * 1.5;
    double near_ground_z_sum = 0.0;
    uint32_t near_ground_z_cnt = 0;

    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
      tf2::Vector3 gp = transform(tf2::Vector3(*iter_x, *iter_y, *iter_z));
      if (std::hypot(gp.x() - sx, gp.y() - sy) <= 2.0) {
        near_ground_z_sum += gp.z();
        near_ground_z_cnt += 1u;
      }

      WorldKey key = worldKey(gp.x(), gp.y(), res);
      auto & cell = cells_[key];
      cell.ground_count_frame += 1u;
      // Exponentially cap ground height history so uphill/downhill transitions stay responsive.
      if (cell.ground_height_count >= 20u) {
        cell.ground_height_sum *= 0.85;
        cell.ground_height_count = 17u;
      }
      cell.ground_height_sum += gp.z();
      cell.ground_height_count += 1u;

      // Per-frame deduplicated 3D-aware raycast marking: only mark a cell for single
      // miss-decay if the 3D ray intersects its obstacle Z-band.
      const double dx = gp.x() - sx;
      const double dy = gp.y() - sy;
      const double dist = std::hypot(dx, dy);
      if (dist > 0.30 && dist <= max_data_range_) {
        const double ux = dx / dist;
        const double uy = dy / dist;
        const double max_clear = dist - 0.15;
        for (double d = 0.20; d < max_clear; d += ray_step) {
          WorldKey rkey = worldKey(sx + ux * d, sy + uy * d, res);
          if (rkey == key) continue;
          auto r_it = cells_.find(rkey);
          if (r_it != cells_.end() &&
              r_it->second.nonground_score > 0.0f &&
              !r_it->second.is_overhead_free &&
              r_it->second.obstacle_min_height <= r_it->second.obstacle_max_height)
          {
            const double ray_z = sz + (d / dist) * (gp.z() - sz);
            if (ray_z >= r_it->second.obstacle_min_height - 0.10 &&
                ray_z <= r_it->second.obstacle_max_height + 0.10)
            {
              r_it->second.ray_cleared_frame = true;
            }
          }
        }
      }
    }
    if (near_ground_z_cnt >= 5u) {
      const double frame_z = near_ground_z_sum / static_cast<double>(near_ground_z_cnt);
      robot_local_ground_z_ = has_robot_local_ground_z_
        ? (0.7 * robot_local_ground_z_ + 0.3 * frame_z)
        : frame_z;
      has_robot_local_ground_z_ = true;
    }
    have_new_ground_ = true;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(node->get_logger(),
      "GroundConsistencyLayer: Failed to process ground cloud: %s", e.what());
  }
}

void GroundConsistencyLayer::nongroundCloudCallback(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  auto node = node_.lock();
  if (!node) return;

  if (!msg || msg->data.empty()) {
    RCLCPP_DEBUG(node->get_logger(),
      "GroundConsistencyLayer: Received empty non-ground point cloud");
    return;
  }

  if (msg->point_step == 0) {
    RCLCPP_WARN(node->get_logger(),
      "GroundConsistencyLayer: Invalid non-ground point cloud (point_step=0)");
    return;
  }

  geometry_msgs::msg::TransformStamped tf_stamped;
  if (!lookupTF(tf_buffer_, global_frame_, msg->header.frame_id,
                msg->header.stamp, tf_timeout_, tf_stamped)) {
    RCLCPP_DEBUG(node->get_logger(),
      "GroundConsistencyLayer: TF lookup failed for non-ground cloud from %s",
      msg->header.frame_id.c_str());
    return;
  }

  tf2::Transform transform;
  tf2::fromMsg(tf_stamped.transform, transform);
  const double res = getResolution();

  try {
    sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");

    std::lock_guard<std::mutex> lock(mutex_);

    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
      tf2::Vector3 gp = transform(tf2::Vector3(*iter_x, *iter_y, *iter_z));

      // Apply maximum height filter in global_frame_ after TF transformation
      if (gp.z() > maximum_height_filter_) {
        continue;
      }

      WorldKey key = worldKey(gp.x(), gp.y(), res);
      auto & cell = cells_[key];
      cell.nonground_count_frame += 1u;
      cell.obstacle_min_height_frame = std::min(cell.obstacle_min_height_frame, gp.z());
      cell.obstacle_max_height_frame = std::max(cell.obstacle_max_height_frame, gp.z());
      const int zbin = std::clamp(
        static_cast<int>(std::floor((gp.z() - CellData::kZHistMin) / CellData::kZHistRes)),
        0, CellData::kZHistBins - 1);
      if (cell.z_hist_frame[zbin] < 255) {
        cell.z_hist_frame[zbin]++;
      }
    }
    have_new_nonground_ = true;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(node->get_logger(),
      "GroundConsistencyLayer: Failed to process non-ground cloud: %s", e.what());
  }
}

void GroundConsistencyLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid,
  int min_i, int min_j, int max_i, int max_j)
{
  std::lock_guard<std::mutex> lock(mutex_);

  unsigned char * master_array = master_grid.getCharMap();
  unsigned int size_x = master_grid.getSizeInCellsX();
  const double res = getResolution();

  // Write pre-computed costs to master grid by iterating over master grid cells
  // and looking up the corresponding world-key cell.  This avoids quantization
  // mismatch between the global world-key grid (floor(wx/res)) and the rolling-
  // window master grid ((wx-origin)/res) which can leave gaps as NO_INFORMATION.
  for (int j = min_j; j < max_j; ++j) {
    for (int i = min_i; i < max_i; ++i) {
      double wx, wy;
      master_grid.mapToWorld(static_cast<unsigned int>(i),
                             static_cast<unsigned int>(j), wx, wy);
      WorldKey key = worldKey(wx, wy, res);
      auto it = cells_.find(key);
      if (it != cells_.end()) {
        const unsigned char prev = master_array[j * size_x + i];
        const unsigned char next = it->second.computed_cost;
        // Preserve static_layer obstacles unless this cell is an explicit overhead clearance (e.g. doorway/tunnel).
        if (prev == nav2_costmap_2d::NO_INFORMATION ||
            next == nav2_costmap_2d::LETHAL_OBSTACLE ||
            (next == nav2_costmap_2d::FREE_SPACE && it->second.is_overhead_free))
        {
          master_array[j * size_x + i] = next;
          cells_updated_this_cycle_++;
        }
      }
    }
  }

  // Clear footprint on the master grid (after writing costs so it takes priority)
  if (footprint_clearing_enabled_ && !transformed_footprint_.empty()) {
    master_grid.setConvexPolygonCost(transformed_footprint_, nav2_costmap_2d::FREE_SPACE);
  }

  // Record KPI metrics
  if (kpi_enabled_ && kpi_tracker_) {
    KPISnapshot snapshot;
    snapshot.timestamp = std::chrono::system_clock::now();
    snapshot.total_cycle_latency_ms = kpi_tracker_->getTotalTime();
    snapshot.cells_updated = cells_updated_this_cycle_;
    snapshot.cells_decayed = cells_decayed_this_cycle_;
    snapshot.total_ground_cells = total_ground_cells_;
    snapshot.total_nonground_cells = total_nonground_cells_;
    
    size_t entries = cells_.size();
    const size_t node_overhead = 56;
    size_t mem_bytes = entries * (node_overhead + sizeof(WorldKey) + sizeof(CellData)) +
                       std::max(entries, size_t(16)) * 8;
    snapshot.memory_usage_mb = mem_bytes / (1024.0 * 1024.0);
    
    snapshot.ground_points_processed = ground_points_this_cycle_;
    snapshot.nonground_points_processed = nonground_points_this_cycle_;
    
    kpi_tracker_->recordSnapshot(snapshot);
  }
}



}  // namespace nav2_ground_consistency_costmap_plugin

PLUGINLIB_EXPORT_CLASS(
  nav2_ground_consistency_costmap_plugin::GroundConsistencyLayer,
  nav2_costmap_2d::Layer)
