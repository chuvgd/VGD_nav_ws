#ifndef ROG_TERRAIN_PERCEPTION__CONFIG__TERRAIN_CONFIG_HPP_
#define ROG_TERRAIN_PERCEPTION__CONFIG__TERRAIN_CONFIG_HPP_

#include <string>

namespace rog_terrain_perception {

// Runtime snapshot for the P1 column projection.  This is a plain C++ struct:
// ROS2 parameters/YAML are loaded by ros/parameter_loader and copied here.
struct ColumnProjectionConfig {
  double gap_fill{0.15};
  int min_observed{2};
  double min_clearance{0.10};
  double robot_height{0.235};
  double step_height_thresh{0.11};
  double wall_height_delta_min{0.50};
  double wall_occupancy_ratio_min{0.80};
  double tunnel_occupancy_ratio_max{0.60};
};

// Complete runtime parameter snapshot for the perception pipeline.  ROS2
// parameter names stay flat in the YAML; ros/parameter_loader is the only
// place that reads them.
struct TerrainConfig {
  std::string cloud_topic{"registered_scan"};
  std::string odom_frame{"odom"};
  std::string sensor_frame{"front_mid360"};
  std::string robot_frame{"base_footprint"};
  double tf_timeout{0.1};
  double publish_rate{25.0};

  double resolution{0.05};
  double window_size_x{12.0};
  double window_size_y{12.0};
  double window_size_z{3.0};
  double z_lower_margin{0.80};

  int l_hit{22};
  int l_miss{20};
  int l_miss_ray{20};
  int l_min{-15};
  int l_max{45};
  int l_occ_thresh{20};

  double ground_decay_keep{6.0};
  double ground_decay_clear{12.0};
  double body_decay_keep{0.7};
  double body_decay_clear{1.3};

  bool enable_angular_clearing{true};
  double angular_clear_range{6.0};
  double angular_clear_margin{0.25};
  double angular_clear_min_age{0.40};

  double min_clearance{0.10};
  double robot_height{0.235};
  double overhead_max_height{1.20};
  double max_slope_deg{22.0};
  double step_height_thresh{0.11};
  double max_drop_height{0.14};
  double drop_slope_tan{0.45};
  double drop_lookahead_dist{0.40};
  double terrain_analysis_max_range{3.2};
  int min_body_obs_neighbors{1};
  double max_data_range{10.0};
  double self_filter_radius{0.50};
  double self_filter_height{0.65};
  bool enable_raycasting{true};
  bool free_space_overhead{true};
  int overhead_min_component_cells{3};
  double overhead_z_tolerance{0.15};
  double overhead_clearance_margin{0.05};
  bool overhead_memory{true};
  int overhead_memory_min_views{2};
  double overhead_memory_lifetime{300.0};

  ColumnProjectionConfig column;
};

} // namespace rog_terrain_perception

#endif // ROG_TERRAIN_PERCEPTION__CONFIG__TERRAIN_CONFIG_HPP_
