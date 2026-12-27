#ifndef ROG_TERRAIN_PERCEPTION__PIPELINE__TERRAIN_PIPELINE_HPP_
#define ROG_TERRAIN_PERCEPTION__PIPELINE__TERRAIN_PIPELINE_HPP_

#include <Eigen/Dense>
#include <array>
#include <cstdint>
#include <vector>

#include "rog_terrain_perception/config/terrain_config.hpp"
#include "rog_terrain_perception/core/sliding_voxel_map.hpp"
#include "rog_terrain_perception/semantics/overhead_memory.hpp"
#include "rog_terrain_perception/types/perception_types.hpp"
#include "rog_terrain_perception/types/semantic_types.hpp"

namespace rog_terrain_perception {
namespace pipeline {

struct TerrainPipelineInput {
  std::vector<Eigen::Vector3d> points_odom;
  bool have_sensor_origin{false};
  double sx{0.0}, sy{0.0}, sz{0.0};
  double rx{0.0}, ry{0.0}, rz{0.0};
  double stamp_sec{0.0};
  bool pub_ground{false};
  bool pub_overhead{false};
  bool pub_debug{false};
};

struct TerrainPipelineOutput {
  bool valid{false};
  std::vector<int8_t> terrain_grid;
  std::vector<Eigen::Vector3d> ground_points;
  std::vector<Eigen::Vector3d> obstacle_points;
  std::vector<Eigen::Vector3d> overhead_points;
  std::vector<std::array<float, 4>> debug_points;
  int overhead_candidates{0};
  int overhead_component_columns{0};
  double grid_origin_x{0.0};
  double grid_origin_y{0.0};
  double grid_origin_z{0.0};
  int width{0};
  int height{0};
  double resolution{0.05};
};

// ROS-independent terrain pipeline.  It owns the sliding map and all per-frame
// algorithm buffers.  Map/raycast updates run on every processCloud() call;
// semantic processing and the returned snapshot are rate-limited by
// semantic_rate.  Publishing is no longer part of this class.
class TerrainPipeline {
public:
  void initialize(const TerrainConfig &config);

  bool processCloud(const TerrainPipelineInput &input,
                    TerrainPipelineOutput &output);

  int width() const { return map_.nx_; }
  int height() const { return map_.ny_; }
  int depth() const { return map_.nz_; }
  double resolution() const { return map_.resolution_; }

private:
  TerrainConfig config_;
  core::SlidingVoxelMap map_;
  semantics::OverheadMemory overhead_memory_;

  // Angular-bin max-range image (1 deg azimuth x 2 deg elevation)
  static constexpr int kAzBins = 360;
  static constexpr int kElBins = 45;
  static constexpr double kElMinDeg = -30.0;
  static constexpr double kElStepDeg = 2.0;
  std::vector<float> bin_max_range_;

  // Reusable per-frame scratch buffers.
  std::vector<double> ground_z_;
  std::vector<double> ground_z_smooth_;
  std::vector<uint8_t> ground_valid_;
  std::vector<uint8_t> ground_gap_dist_;
  std::vector<int> bfs_queue_;
  std::vector<uint8_t> float_visited_;
  std::vector<int> float_comp_cells_;
  std::vector<uint8_t> raw_body_obs_;
  std::vector<double> z_smooth_;
  std::vector<uint8_t> z_smooth_valid_;
  std::vector<SemanticType> sem_grid_;
  std::vector<uint8_t> active_obs_grid_;
  std::vector<int8_t> terrain_grid_buf_;
  std::vector<Eigen::Vector3d> ground_pts_buf_;
  std::vector<Eigen::Vector3d> obs_pts_buf_;
  std::vector<Eigen::Vector3d> overhead_pts_buf_;
  std::vector<std::array<float, 4>> debug_pts_buf_;

  static constexpr int kSlopeRadius = 3;
  static constexpr int kSlopeSize = 2 * kSlopeRadius + 1;
  std::array<double, kSlopeSize * kSlopeSize> nbr_dist_lut_{};

  bool time_origin_set_{false};
  double time_origin_sec_{0.0};
  bool has_semantic_{false};
  double last_semantic_sec_{0.0};
};

} // namespace pipeline
} // namespace rog_terrain_perception

#endif // ROG_TERRAIN_PERCEPTION__PIPELINE__TERRAIN_PIPELINE_HPP_
