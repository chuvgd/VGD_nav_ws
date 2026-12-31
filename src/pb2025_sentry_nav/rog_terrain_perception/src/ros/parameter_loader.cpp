#include "rog_terrain_perception/ros/parameter_loader.hpp"

#include <algorithm>
#include <cmath>

namespace rog_terrain_perception {

TerrainConfig loadTerrainConfig(rclcpp::Node &node) {
  TerrainConfig cfg;

  cfg.cloud_topic =
      node.declare_parameter<std::string>("cloud_topic", cfg.cloud_topic);
  cfg.terrain_grid_topic = node.declare_parameter<std::string>(
      "terrain_grid_topic", cfg.terrain_grid_topic);
  cfg.obstacle_topic =
      node.declare_parameter<std::string>("obstacle_topic", cfg.obstacle_topic);
  cfg.ground_topic =
      node.declare_parameter<std::string>("ground_topic", cfg.ground_topic);
  cfg.overhead_topic =
      node.declare_parameter<std::string>("overhead_topic", cfg.overhead_topic);
  cfg.layer_type_topic = node.declare_parameter<std::string>(
      "layer_type_topic", cfg.layer_type_topic);
  cfg.odom_frame =
      node.declare_parameter<std::string>("odom_frame", cfg.odom_frame);
  cfg.sensor_frame =
      node.declare_parameter<std::string>("sensor_frame", cfg.sensor_frame);
  cfg.robot_frame =
      node.declare_parameter<std::string>("robot_frame", cfg.robot_frame);
  cfg.tf_timeout = std::clamp(
      node.declare_parameter<double>("tf_timeout", cfg.tf_timeout), 0.0, 2.0);
  cfg.semantic_rate =
      node.declare_parameter<double>("semantic_rate", cfg.semantic_rate);
  cfg.publish_rate = std::max(
      0.5, node.declare_parameter<double>("publish_rate", cfg.publish_rate));

  cfg.resolution = std::max(
      0.02, node.declare_parameter<double>("resolution", cfg.resolution));
  cfg.resolution_z = std::max(
      0.0, node.declare_parameter<double>("resolution_z", cfg.resolution_z));
  cfg.window_size_x = std::max(
      1.0, node.declare_parameter<double>("window_size_x", cfg.window_size_x));
  cfg.window_size_y = std::max(
      1.0, node.declare_parameter<double>("window_size_y", cfg.window_size_y));
  cfg.window_size_z = std::max(
      0.5, node.declare_parameter<double>("window_size_z", cfg.window_size_z));
  cfg.z_lower_margin = std::max(0.0, node.declare_parameter<double>(
                                         "z_lower_margin", cfg.z_lower_margin));

  cfg.l_hit = std::clamp<int64_t>(
      node.declare_parameter<int>("l_hit", cfg.l_hit), 1, 127);
  cfg.l_miss_ray = std::clamp<int64_t>(
      node.declare_parameter<int>("l_miss_ray", cfg.l_miss_ray), 1, 127);
  cfg.l_min = std::clamp<int64_t>(
      node.declare_parameter<int>("l_min", cfg.l_min), -127, -1);
  cfg.l_max = std::clamp<int64_t>(
      node.declare_parameter<int>("l_max", cfg.l_max), 1, 127);
  cfg.l_occ_thresh = std::clamp<int64_t>(
      node.declare_parameter<int>("l_occ_thresh", cfg.l_occ_thresh), 1,
      cfg.l_max);

  cfg.ground_decay_keep =
      std::max(0.0, node.declare_parameter<double>("ground_decay_keep",
                                                   cfg.ground_decay_keep));
  cfg.ground_decay_clear =
      std::max(0.0, node.declare_parameter<double>("ground_decay_clear",
                                                   cfg.ground_decay_clear));
  if (cfg.ground_decay_clear > 0.0 &&
      cfg.ground_decay_clear < cfg.ground_decay_keep) {
    RCLCPP_WARN(node.get_logger(),
                "ground_decay_clear (%.2f) < ground_decay_keep (%.2f); "
                "clamping to ground_decay_keep",
                cfg.ground_decay_clear, cfg.ground_decay_keep);
    cfg.ground_decay_clear = cfg.ground_decay_keep;
  }
  cfg.body_decay_keep =
      std::max(0.0, node.declare_parameter<double>("body_decay_keep",
                                                   cfg.body_decay_keep));
  cfg.body_decay_clear =
      std::max(0.0, node.declare_parameter<double>("body_decay_clear",
                                                   cfg.body_decay_clear));
  if (cfg.body_decay_clear > 0.0 &&
      cfg.body_decay_clear < cfg.body_decay_keep) {
    RCLCPP_WARN(node.get_logger(),
                "body_decay_clear (%.2f) < body_decay_keep (%.2f); "
                "clamping to body_decay_keep",
                cfg.body_decay_clear, cfg.body_decay_keep);
    cfg.body_decay_clear = cfg.body_decay_keep;
  }

  cfg.min_clearance = std::max(
      0.0, node.declare_parameter<double>("min_clearance", cfg.min_clearance));
  cfg.clearance_margin =
      std::max(0.0, node.declare_parameter<double>("clearance_margin",
                                                   cfg.clearance_margin));
  cfg.robot_height = std::max(
      cfg.min_clearance + 0.05,
      node.declare_parameter<double>("robot_height", cfg.robot_height));
  cfg.column_gap_fill =
      std::max(0.0, node.declare_parameter<double>("column_gap_fill",
                                                   cfg.column_gap_fill));
  cfg.step_height_thresh =
      std::max(0.02, node.declare_parameter<double>("step_height_thresh",
                                                    cfg.step_height_thresh));
  cfg.sparse_beam_evidence = node.declare_parameter<bool>(
      "sparse_beam_evidence", cfg.sparse_beam_evidence);
  cfg.tunnel_gap_max_dist =
      std::max(0.2, node.declare_parameter<double>("tunnel_gap_max_dist",
                                                   cfg.tunnel_gap_max_dist));
  cfg.normal_gap_max_dist =
      std::max(0.1, node.declare_parameter<double>("normal_gap_max_dist",
                                                   cfg.normal_gap_max_dist));

  cfg.max_slope_deg = std::clamp(
      node.declare_parameter<double>("max_slope_deg", cfg.max_slope_deg), 1.0,
      85.0);
  cfg.max_drop_height =
      std::max(0.0, node.declare_parameter<double>("max_drop_height",
                                                   cfg.max_drop_height));
  cfg.drop_slope_tan =
      std::max(0.05, node.declare_parameter<double>("drop_slope_tan",
                                                    cfg.drop_slope_tan));
  cfg.structure_memory_sec = std::clamp(
      node.declare_parameter<double>("structure_memory_sec", cfg.structure_memory_sec), 0., 600.);
  cfg.drop_hold_sec = std::clamp(
      node.declare_parameter<double>("drop_hold_sec", cfg.drop_hold_sec), 0.,
      2.);
  cfg.drop_lookahead_dist = std::max(
      cfg.resolution, node.declare_parameter<double>("drop_lookahead_dist",
                                                     cfg.drop_lookahead_dist));
  cfg.terrain_analysis_max_range = std::max(
      0.5, node.declare_parameter<double>("terrain_analysis_max_range",
                                          cfg.terrain_analysis_max_range));
  cfg.min_body_obs_neighbors = std::clamp<int64_t>(
      node.declare_parameter<int>("min_body_obs_neighbors",
                                  cfg.min_body_obs_neighbors),
      0, 8);

  cfg.enable_soft_slope_cost = node.declare_parameter<bool>(
      "enable_soft_slope_cost", cfg.enable_soft_slope_cost);
  cfg.soft_slope_start_deg =
      std::clamp(node.declare_parameter<double>("soft_slope_start_deg",
                                                cfg.soft_slope_start_deg),
                 1.0, std::max(1.5, cfg.max_slope_deg - 0.5));
  cfg.soft_slope_max_cost =
      std::clamp<int64_t>(node.declare_parameter<int>("soft_slope_max_cost",
                                                      cfg.soft_slope_max_cost),
                          1, 99);

  cfg.max_data_range = std::max(1.0, node.declare_parameter<double>(
                                         "max_data_range", cfg.max_data_range));
  cfg.self_filter_radius =
      std::max(0.0, node.declare_parameter<double>("self_filter_radius",
                                                   cfg.self_filter_radius));
  cfg.self_filter_height =
      std::max(0.0, node.declare_parameter<double>("self_filter_height",
                                                   cfg.self_filter_height));
  cfg.enable_raycasting =
      node.declare_parameter<bool>("enable_raycasting", cfg.enable_raycasting);
  cfg.enable_parallel =
      node.declare_parameter<bool>("enable_parallel", cfg.enable_parallel);
  cfg.emit_free_cells =
      node.declare_parameter<bool>("emit_free_cells", cfg.emit_free_cells);

  const double eff_res_z = (cfg.resolution_z > 1e-4)
                               ? std::max(0.01, cfg.resolution_z)
                               : cfg.resolution;
  const int req_nz =
      static_cast<int>(std::round(cfg.window_size_z / eff_res_z));
  if (req_nz > 64) {
    RCLCPP_WARN(node.get_logger(),
                "window_size_z / resolution_z = %d exceeds 64-bit column mask "
                "limit; clamping to 64 voxels (%.2fm). Set resolution_z: 0.05 "
                "when running resolution: 0.025 XY to preserve a 3.0m Z span.",
                req_nz, 64.0 * eff_res_z);
  }
  if (cfg.robot_height + 0.05 < cfg.self_filter_height) {
    RCLCPP_INFO(node.get_logger(),
                "Folding-tunnel sentry clearance mode: robot_height (%.3fm) < "
                "self_filter_height (%.3fm). Minimum estimated headroom "
                "including margin: %.3fm.",
                cfg.robot_height, cfg.self_filter_height,
                cfg.robot_height + cfg.clearance_margin);
  }

  return cfg;
}

bool applyRuntimeParameterUpdates(const std::vector<rclcpp::Parameter> &params,
                                  TerrainConfig &cfg,
                                  std::string &reject_reason) {
  TerrainConfig next = cfg;
  for (const auto &p : params) {
    const std::string &name = p.get_name();
    if (name == "resolution" || name == "resolution_z" ||
        name == "window_size_x" || name == "window_size_y" ||
        name == "window_size_z" || name == "cloud_topic" ||
        name == "odom_frame" || name == "sensor_frame" ||
        name == "robot_frame") {
      reject_reason = "Parameter '" + name + "' requires node restart";
      return false;
    } else if (name == "semantic_rate") {
      next.semantic_rate = std::max(0.5, p.as_double());
    } else if (name == "publish_rate") {
      next.publish_rate = std::max(0.5, p.as_double());
    } else if (name == "tf_timeout") {
      next.tf_timeout = std::clamp(p.as_double(), 0.0, 2.0);
    } else if (name == "z_lower_margin") {
      next.z_lower_margin = std::max(0.0, p.as_double());
    } else if (name == "l_hit") {
      next.l_hit = std::clamp(static_cast<int>(p.as_int()), 1, 127);
    } else if (name == "l_miss_ray") {
      next.l_miss_ray = std::clamp(static_cast<int>(p.as_int()), 1, 127);
    } else if (name == "l_min") {
      next.l_min = std::clamp(static_cast<int>(p.as_int()), -127, -1);
    } else if (name == "l_max") {
      next.l_max = std::clamp(static_cast<int>(p.as_int()), 1, 127);
    } else if (name == "l_occ_thresh") {
      next.l_occ_thresh =
          std::clamp(static_cast<int>(p.as_int()), 1, next.l_max);
    } else if (name == "ground_decay_keep") {
      next.ground_decay_keep = std::max(0.0, p.as_double());
    } else if (name == "ground_decay_clear") {
      next.ground_decay_clear = std::max(0.0, p.as_double());
    } else if (name == "body_decay_keep") {
      next.body_decay_keep = std::max(0.0, p.as_double());
    } else if (name == "body_decay_clear") {
      next.body_decay_clear = std::max(0.0, p.as_double());
    } else if (name == "min_clearance") {
      next.min_clearance = std::max(0.0, p.as_double());
    } else if (name == "clearance_margin") {
      next.clearance_margin = std::max(0.0, p.as_double());
    } else if (name == "robot_height") {
      next.robot_height = std::max(next.min_clearance + 0.05, p.as_double());
    } else if (name == "column_gap_fill") {
      next.column_gap_fill = std::max(0.0, p.as_double());
    } else if (name == "step_height_thresh") {
      next.step_height_thresh = std::max(0.02, p.as_double());
    } else if (name == "tunnel_gap_max_dist") {
      next.tunnel_gap_max_dist = std::max(0.2, p.as_double());
    } else if (name == "normal_gap_max_dist") {
      next.normal_gap_max_dist = std::max(0.1, p.as_double());
    } else if (name == "max_slope_deg") {
      next.max_slope_deg = std::clamp(p.as_double(), 1.0, 85.0);
    } else if (name == "max_drop_height") {
      next.max_drop_height = std::max(0.0, p.as_double());
    } else if (name == "drop_slope_tan") {
      next.drop_slope_tan = std::max(0.05, p.as_double());
    } else if (name == "structure_memory_sec") {
      next.structure_memory_sec = std::clamp(p.as_double(), 0., 600.);
    } else if (name == "drop_hold_sec") {
      next.drop_hold_sec = std::clamp(p.as_double(), 0., 2.);
    } else if (name == "drop_lookahead_dist") {
      next.drop_lookahead_dist = std::max(next.resolution, p.as_double());
    } else if (name == "terrain_analysis_max_range") {
      next.terrain_analysis_max_range = std::max(0.5, p.as_double());
    } else if (name == "min_body_obs_neighbors") {
      next.min_body_obs_neighbors =
          std::clamp(static_cast<int>(p.as_int()), 0, 8);
    } else if (name == "enable_soft_slope_cost") {
      next.enable_soft_slope_cost = p.as_bool();
    } else if (name == "soft_slope_start_deg") {
      next.soft_slope_start_deg = std::clamp(p.as_double(), 1.0, 84.5);
    } else if (name == "soft_slope_max_cost") {
      next.soft_slope_max_cost =
          std::clamp(static_cast<int>(p.as_int()), 1, 99);
    } else if (name == "max_data_range") {
      next.max_data_range = std::max(1.0, p.as_double());
    } else if (name == "self_filter_radius") {
      next.self_filter_radius = std::max(0.0, p.as_double());
    } else if (name == "self_filter_height") {
      next.self_filter_height = std::max(0.0, p.as_double());
    } else if (name == "enable_raycasting") {
      next.enable_raycasting = p.as_bool();
    } else if (name == "enable_parallel") {
      next.enable_parallel = p.as_bool();
    } else if (name == "emit_free_cells") {
      next.emit_free_cells = p.as_bool();
    }
  }
  if (next.l_occ_thresh > next.l_max) {
    next.l_occ_thresh = next.l_max;
  }
  if (next.ground_decay_clear > 0.0 &&
      next.ground_decay_clear < next.ground_decay_keep) {
    next.ground_decay_clear = next.ground_decay_keep;
  }
  if (next.soft_slope_start_deg >= next.max_slope_deg - 0.5) {
    next.soft_slope_start_deg = std::max(1.0, next.max_slope_deg - 0.5);
  }
  if (next.body_decay_clear > 0.0 &&
      next.body_decay_clear < next.body_decay_keep) {
    next.body_decay_clear = next.body_decay_keep;
  }
  cfg = next;
  return true;
}

} // namespace rog_terrain_perception
