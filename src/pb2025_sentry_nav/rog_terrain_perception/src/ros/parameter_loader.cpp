#include "rog_terrain_perception/ros/parameter_loader.hpp"

#include <algorithm>

namespace rog_terrain_perception {

TerrainConfig loadTerrainConfig(rclcpp::Node &node) {
  TerrainConfig cfg;

  cfg.cloud_topic =
      node.declare_parameter<std::string>("cloud_topic", cfg.cloud_topic);
  cfg.odom_frame =
      node.declare_parameter<std::string>("odom_frame", cfg.odom_frame);
  cfg.sensor_frame =
      node.declare_parameter<std::string>("sensor_frame", cfg.sensor_frame);
  cfg.robot_frame =
      node.declare_parameter<std::string>("robot_frame", cfg.robot_frame);
  cfg.tf_timeout = node.declare_parameter<double>("tf_timeout", cfg.tf_timeout);
  cfg.publish_rate =
      node.declare_parameter<double>("publish_rate", cfg.publish_rate);

  cfg.resolution = std::max(
      0.02, node.declare_parameter<double>("resolution", cfg.resolution));
  cfg.window_size_x =
      node.declare_parameter<double>("window_size_x", cfg.window_size_x);
  cfg.window_size_y =
      node.declare_parameter<double>("window_size_y", cfg.window_size_y);
  cfg.window_size_z =
      node.declare_parameter<double>("window_size_z", cfg.window_size_z);
  cfg.z_lower_margin =
      node.declare_parameter<double>("z_lower_margin", cfg.z_lower_margin);

  cfg.l_hit = node.declare_parameter<int>("l_hit", cfg.l_hit);
  cfg.l_miss = node.declare_parameter<int>("l_miss", cfg.l_miss);
  cfg.l_miss_ray = node.declare_parameter<int>("l_miss_ray", cfg.l_miss);
  cfg.l_min = node.declare_parameter<int>("l_min", cfg.l_min);
  cfg.l_max = node.declare_parameter<int>("l_max", cfg.l_max);
  cfg.l_occ_thresh =
      node.declare_parameter<int>("l_occ_thresh", cfg.l_occ_thresh);

  cfg.ground_decay_keep = node.declare_parameter<double>("ground_decay_keep",
                                                         cfg.ground_decay_keep);
  cfg.ground_decay_clear = node.declare_parameter<double>(
      "ground_decay_clear", cfg.ground_decay_clear);
  cfg.body_decay_keep =
      node.declare_parameter<double>("body_decay_keep", cfg.body_decay_keep);
  cfg.body_decay_clear =
      node.declare_parameter<double>("body_decay_clear", cfg.body_decay_clear);

  cfg.enable_angular_clearing = node.declare_parameter<bool>(
      "enable_angular_clearing", cfg.enable_angular_clearing);
  cfg.angular_clear_range = node.declare_parameter<double>(
      "angular_clear_range", cfg.angular_clear_range);
  cfg.angular_clear_margin = node.declare_parameter<double>(
      "angular_clear_margin", cfg.angular_clear_margin);
  cfg.angular_clear_min_age = node.declare_parameter<double>(
      "angular_clear_min_age", cfg.angular_clear_min_age);

  cfg.min_clearance =
      node.declare_parameter<double>("min_clearance", cfg.min_clearance);
  cfg.robot_height =
      node.declare_parameter<double>("robot_height", cfg.robot_height);
  cfg.overhead.max_height = node.declare_parameter<double>(
      "overhead_max_height", cfg.overhead.max_height);
  cfg.max_slope_deg =
      node.declare_parameter<double>("max_slope_deg", cfg.max_slope_deg);
  cfg.step_height_thresh = node.declare_parameter<double>(
      "step_height_thresh", cfg.step_height_thresh);
  cfg.max_drop_height =
      node.declare_parameter<double>("max_drop_height", cfg.max_drop_height);
  cfg.drop_slope_tan =
      node.declare_parameter<double>("drop_slope_tan", cfg.drop_slope_tan);
  cfg.drop_lookahead_dist = node.declare_parameter<double>(
      "drop_lookahead_dist", cfg.drop_lookahead_dist);
  cfg.terrain_analysis_max_range = node.declare_parameter<double>(
      "terrain_analysis_max_range", cfg.terrain_analysis_max_range);
  cfg.min_body_obs_neighbors = node.declare_parameter<int>(
      "min_body_obs_neighbors", cfg.min_body_obs_neighbors);
  cfg.max_data_range =
      node.declare_parameter<double>("max_data_range", cfg.max_data_range);
  cfg.self_filter_radius = node.declare_parameter<double>(
      "self_filter_radius", cfg.self_filter_radius);
  cfg.self_filter_height = node.declare_parameter<double>(
      "self_filter_height", cfg.self_filter_height);
  cfg.enable_raycasting =
      node.declare_parameter<bool>("enable_raycasting", cfg.enable_raycasting);
  cfg.overhead.free_space = node.declare_parameter<bool>(
      "free_space_overhead", cfg.overhead.free_space);
  cfg.overhead.robot_ground = node.declare_parameter<bool>(
      "overhead_robot_ground_reference", cfg.overhead.robot_ground);
  cfg.overhead.robot_ground_radius = node.declare_parameter<double>(
      "overhead_robot_ground_radius", cfg.overhead.robot_ground_radius);
  cfg.overhead.robot_ground_clearance_margin =
      node.declare_parameter<double>(
          "overhead_robot_ground_clearance_margin",
          cfg.overhead.robot_ground_clearance_margin);
  cfg.overhead.robot_ground_min_component_cells =
      node.declare_parameter<int>("overhead_robot_ground_min_component_cells",
                                  cfg.overhead.robot_ground_min_component_cells);
  cfg.overhead.min_component_cells = node.declare_parameter<int>(
      "overhead_min_component_cells", cfg.overhead.min_component_cells);
  cfg.overhead.z_tolerance = node.declare_parameter<double>(
      "overhead_z_tolerance", cfg.overhead.z_tolerance);
  cfg.overhead.clearance_margin = node.declare_parameter<double>(
      "overhead_clearance_margin", cfg.overhead.clearance_margin);
  cfg.overhead.memory =
      node.declare_parameter<bool>("overhead_memory", cfg.overhead.memory);
  cfg.overhead.memory_min_views = node.declare_parameter<int>(
      "overhead_memory_min_views", cfg.overhead.memory_min_views);
  cfg.overhead.memory_min_component_cells = node.declare_parameter<int>(
      "overhead_memory_min_component_cells",
      cfg.overhead.memory_min_component_cells);
  cfg.overhead.memory_lifetime = node.declare_parameter<double>(
      "overhead_memory_lifetime", cfg.overhead.memory_lifetime);

  cfg.column.gap_fill =
      node.declare_parameter<double>("column_gap_fill", cfg.column.gap_fill);
  cfg.column.min_observed = node.declare_parameter<int>(
      "column_min_observed", cfg.column.min_observed);
  cfg.column.wall_height_delta_min = node.declare_parameter<double>(
      "column_wall_height_delta_min", cfg.column.wall_height_delta_min);
  cfg.column.wall_occupancy_ratio_min = node.declare_parameter<double>(
      "column_wall_occupancy_ratio_min", cfg.column.wall_occupancy_ratio_min);
  cfg.column.tunnel_occupancy_ratio_max =
      node.declare_parameter<double>("column_tunnel_occupancy_ratio_max",
                                     cfg.column.tunnel_occupancy_ratio_max);

  cfg.column.min_clearance = cfg.min_clearance;
  cfg.column.robot_height = cfg.robot_height;
  cfg.column.step_height_thresh = cfg.step_height_thresh;
  return cfg;
}

} // namespace rog_terrain_perception
