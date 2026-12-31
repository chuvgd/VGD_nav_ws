#ifndef ROG_TERRAIN_PERCEPTION__CONFIG__TERRAIN_CONFIG_HPP_
#define ROG_TERRAIN_PERCEPTION__CONFIG__TERRAIN_CONFIG_HPP_

#include <string>

namespace rog_terrain_perception {

// Complete runtime configuration for V3 terrain perception (RoboMaster Sentry +
// Nav2).  ROS2 parameter names stay flat in YAML; ros/parameter_loader is the
// single place that declares, validates, and hot-reloads them.
struct TerrainConfig {
  // ROS / TF / scheduling
  std::string cloud_topic{"registered_scan"};
  std::string terrain_grid_topic{"rog_terrain/terrain_grid"};
  std::string obstacle_topic{"rog_terrain/obstacle_points"};
  std::string ground_topic{"rog_terrain/ground_points"};
  std::string overhead_topic{"rog_terrain/overhead_points"};
  std::string layer_type_topic{"rog_terrain/layer_type"};
  std::string odom_frame{"odom"};
  std::string sensor_frame{"front_mid360"};
  std::string robot_frame{"base_footprint"};
  double tf_timeout{0.1};
  double semantic_rate{50.0};
  double publish_rate{25.0};

  // 3D Robocentric sliding bitboard map.
  // Supports anisotropic Z resolution (`resolution_z <= 0` auto-matches
  // `resolution`, or set e.g. resolution=0.025 XY + resolution_z=0.05 Z to
  // match HERO_2026_Sentry_NAV's 2.5cm Nav2 costmap while keeping full 3m Z).
  double resolution{0.05};
  double resolution_z{0.0};
  double window_size_x{12.0};
  double window_size_y{12.0};
  double window_size_z{3.0};
  double z_lower_margin{0.80};

  // Log-odds occupancy (stored as compact int8_t in 4-byte VoxelCell)
  int l_hit{22};
  int l_miss_ray{20};
  int l_min{-15};
  int l_max{45};
  int l_occ_thresh{20};

  // Sparse dt-scaled temporal fading
  double ground_decay_keep{6.0};
  double ground_decay_clear{12.0};
  double body_decay_keep{0.7};
  double body_decay_clear{1.3};

  // Robot geometry & multi-layer traversability
  double min_clearance{0.10};
  double robot_height{0.235};
  double clearance_margin{0.010};
  double column_gap_fill{0.15};
  double step_height_thresh{0.11};
  double tunnel_gap_max_dist{2.00};
  bool sparse_beam_evidence{false};
  double normal_gap_max_dist{0.50};

  // Slope & drop-off analysis
  double max_slope_deg{22.0};
  double max_landing_rise{
      0.115}; // Upward crest support, independent of descent policy.
  double max_drop_height{0.14};
  double drop_slope_tan{0.45};
  double structure_memory_sec{0.0};
  double drop_hold_sec{0.0};
  double drop_lookahead_dist{0.40};
  double terrain_analysis_max_range{3.2};
  int min_body_obs_neighbors{1};

  // Continuous soft traversal cost (1..soft_slope_max_cost) emitted into
  // OccupancyGrid for navigable slopes in [soft_slope_start_deg,
  // max_slope_deg]. Consumed by RogTerrainLayer (1..99 -> 1..252) +
  // ThetaStarPlanner without marking obstacle_points (SLAM / FastLayer stay
  // lethal-only).
  bool enable_soft_slope_cost{true};
  double soft_slope_start_deg{12.0};
  int soft_slope_max_cost{45};

  // Sensor filtering & parallel execution
  double max_data_range{10.0};
  double self_filter_radius{0.50};
  double self_filter_height{0.65};
  bool enable_raycasting{true};
  bool enable_parallel{true};

  // Nav2 OccupancyGrid output mode:
  // false -> lethal-only (-1 unknown / 100 lethal) for RogTerrainLayer overlay
  // true  -> tri-state (0 free / -1 unknown / 100 lethal) for direct Nav2
  // costmap
  bool emit_free_cells{false};
};

} // namespace rog_terrain_perception

#endif // ROG_TERRAIN_PERCEPTION__CONFIG__TERRAIN_CONFIG_HPP_
