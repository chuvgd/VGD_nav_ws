#ifndef ROG_TERRAIN_PERCEPTION__PIPELINE__TERRAIN_PIPELINE_HPP_
#define ROG_TERRAIN_PERCEPTION__PIPELINE__TERRAIN_PIPELINE_HPP_

#include <Eigen/Dense>
#include <array>
#include <cstdint>
#include <unordered_map>
#include <vector>

#include "rog_terrain_perception/config/terrain_config.hpp"
#include "rog_terrain_perception/core/ray_caster.hpp"
#include "rog_terrain_perception/core/voxel_bitboard_map.hpp"
#include "rog_terrain_perception/semantics/multi_layer_traversability.hpp"
#include "rog_terrain_perception/semantics/slope_drop.hpp"
#include "rog_terrain_perception/types/layer_types.hpp"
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
  double grade_x{0}, grade_y{0};
  bool pub_semantic{false};
};

struct TerrainPipelineOutput {
  bool valid{false};
  std::vector<int8_t> terrain_grid;
  std::vector<Eigen::Vector3d> ground_points;
  std::vector<Eigen::Vector3d> obstacle_points;
  std::vector<Eigen::Vector3d> overhead_points;
  std::vector<std::array<float, 4>> debug_points;
  std::vector<SemanticPoint> semantic_points;
  PipelineTimings timings;
  double grid_origin_x{0.0};
  double grid_origin_y{0.0};
  double grid_origin_z{0.0};
  int width{0};
  int height{0};
  double resolution{0.05};
};

// V3 ROS-independent terrain perception pipeline (Route A + B):
// 4-byte packed bitboard map -> 2-pass parallel raycasting -> sparse decay ->
// bitwise multi-layer Z-intervals -> 3D 0-1 BFS traversability -> slope/drop
// -> Schmitt hysteresis -> Nav2 OccupancyGrid projection.
class TerrainPipeline {
public:
  void initialize(const TerrainConfig &config);

  // Update non-structural runtime thresholds without clearing the voxel map.
  void updateRuntimeConfig(const TerrainConfig &config);

  bool processCloud(const TerrainPipelineInput &input,
                    TerrainPipelineOutput &output);

  int width() const { return map_.nx_; }
  int height() const { return map_.ny_; }
  int depth() const { return map_.nz_; }
  int requestedDepth() const { return map_.requested_nz_; }
  bool depthClamped() const { return map_.nz_clamped_; }
  double resolution() const { return map_.resolution_; }
  double resolutionZ() const { return map_.resolution_z_; }

private:
  // Fixed-size L1-resident open-addressing dedup table for out-of-range ray
  // endpoints (32 KB; eliminates redundant boundary rays in open arenas).
  static constexpr size_t kBoundaryDedupMask = 8191; // 8192 slots
  struct BoundarySlot {
    uint64_t key{0};
    uint32_t gen{0};
  };

  // Odom cell keys survive ring-buffer reuse. Only independent, measured
  // structures can enter the archive. Reprojection never renews an entry.
  struct Structure {
    int gx{}, gy{};
    SemanticType kind{};
    float floor{}, bottom{};
    double last_hit{};
    unsigned votes{};
  };
  std::unordered_map<uint64_t, Structure> structures_;
  void observeStructures(double stamp, double rx, double ry, double rz);
  void recallStructures(double stamp);
  TerrainConfig config_;
  core::VoxelBitboardMap map_;

  std::vector<core::RayEndpoint> ray_endpoints_;
  core::RayCasterScratch ray_scratch_;
  std::array<BoundarySlot, kBoundaryDedupMask + 1> boundary_dedup_{};
  uint32_t boundary_dedup_gen_{0};

  semantics::MultiLayerScratch multi_layer_scratch_;
  semantics::SlopeDropScratch slope_scratch_;
  std::vector<ActiveColumn> active_cols_;
  std::vector<SemanticType> sem_grid_;
  std::vector<uint8_t> active_obs_grid_;

  std::vector<int8_t> terrain_grid_buf_;
  std::vector<Eigen::Vector3d> ground_pts_buf_;
  std::vector<Eigen::Vector3d> obs_pts_buf_;
  std::vector<Eigen::Vector3d> overhead_pts_buf_;
  std::vector<std::array<float, 4>> debug_pts_buf_;

  int slope_radius_{3};
  std::vector<double> nbr_dist_lut_;

  bool time_origin_set_{false};
  double time_origin_sec_{0.0};
  bool has_last_stamp_{false};
  double last_stamp_sec_{0.0};
  bool has_published_{false};
  double last_publish_sec_{0.0};
  bool has_last_decay_{false};
  double last_decay_sec_{0.0};
};

} // namespace pipeline
} // namespace rog_terrain_perception

#endif // ROG_TERRAIN_PERCEPTION__PIPELINE__TERRAIN_PIPELINE_HPP_
