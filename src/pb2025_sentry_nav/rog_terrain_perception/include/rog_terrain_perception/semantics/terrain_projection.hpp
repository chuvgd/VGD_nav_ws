#ifndef ROG_TERRAIN_PERCEPTION__SEMANTICS__TERRAIN_PROJECTION_HPP_
#define ROG_TERRAIN_PERCEPTION__SEMANTICS__TERRAIN_PROJECTION_HPP_

#include "rog_terrain_perception/types/semantic_types.hpp"
#include <Eigen/Dense>
#include <array>
#include <cstdint>
#include <vector>

#include "rog_terrain_perception/core/voxel_bitboard_map.hpp"
#include "rog_terrain_perception/types/layer_types.hpp"

namespace rog_terrain_perception {
namespace semantics {

struct TerrainProjectionOptions {
  double robot_x{0.0};
  double robot_y{0.0};
  double robot_z{0.0};
  double self_filter_radius{0.50};
  bool emit_free_cells{false};
  bool enable_soft_slope_cost{true};
  bool pub_ground{false};
  bool pub_overhead{false};
  bool pub_debug{false};
  std::vector<SemanticPoint> *semantic_points{nullptr};
};

// Stage 6: Build Nav2 OccupancyGrid (lethal-only -1/100 or tri-state 0/-1/100)
// and optional visualization/SLAM PointCloud2 buffers.
void projectTerrain(const core::VoxelBitboardMap &map,
                    const TerrainProjectionOptions &opts,
                    const std::vector<ActiveColumn> &active_cols,
                    const std::vector<uint8_t> &active_obs_grid,
                    std::vector<int8_t> &terrain_grid,
                    std::vector<Eigen::Vector3d> &ground_pts,
                    std::vector<Eigen::Vector3d> &obs_pts,
                    std::vector<Eigen::Vector3d> &overhead_pts,
                    std::vector<std::array<float, 4>> &debug_pts);

} // namespace semantics
} // namespace rog_terrain_perception

#endif // ROG_TERRAIN_PERCEPTION__SEMANTICS__TERRAIN_PROJECTION_HPP_
