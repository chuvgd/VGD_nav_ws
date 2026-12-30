#ifndef ROG_TERRAIN_PERCEPTION__SEMANTICS__MULTI_LAYER_TRAVERSABILITY_HPP_
#define ROG_TERRAIN_PERCEPTION__SEMANTICS__MULTI_LAYER_TRAVERSABILITY_HPP_

#include <cstdint>
#include <vector>

#include "rog_terrain_perception/config/terrain_config.hpp"
#include "rog_terrain_perception/core/voxel_bitboard_map.hpp"
#include "rog_terrain_perception/types/layer_types.hpp"

namespace rog_terrain_perception {
namespace semantics {

struct MultiLayerScratch {
  struct View {
    int gx{}, gy{};
    float x{}, y{}, z{};
    double stamp{-1};
    bool confirmed{};
  };
  std::vector<View> views;
  double stamp{}, grade_x{}, grade_y{};
  std::vector<ColumnLayers> col_layers;
  // Compact 1-byte layer count mirror (57 KB @ 5cm, 100% L2-resident) so BFS
  // skips empty columns without touching 128-byte ColumnLayers structs.
  std::vector<uint8_t> col_layer_count;
  std::vector<uint8_t> visited_layer_mask;
  std::vector<uint8_t> gap_dist;
  std::vector<float> ref_ground_z;
  std::vector<uint8_t> ref_ground_valid;
  // Flat 2-queue 0-1 BFS (cache-contiguous, zero deque chunk overhead).
  std::vector<uint32_t> real_queue;
  std::vector<uint32_t> gap_queue;
  std::vector<int> ref_queue;
  std::vector<uint8_t> raw_body_buf;
};

// Stage 2: Extract vertical solid runs & free headroom intervals per column
// directly from the incremental 64-bit occupancy/free bitboards (TBB-parallel).
void extractColumnLayers(const core::VoxelBitboardMap &map,
                         const TerrainConfig &cfg,
                         std::vector<ColumnLayers> &col_layers,
                         std::vector<uint8_t> *col_layer_count = nullptr);

// Stage 3: 3D robot-seeded 0-1 BFS over (ix, iy, layer_k) with gap continuation
// across occluded tunnel floors, followed by obstacle/overhead resolution and
// morphological body-speck denoising.  Writes resolved active columns into
// `active_cols` and updates `map.col_active_z_` for next-frame ray/decay
// safety.
void solveMultiLayerTraversability(core::VoxelBitboardMap &map,
                                   const TerrainConfig &cfg, double r_x,
                                   double r_y, double r_z,
                                   MultiLayerScratch &scratch,
                                   std::vector<ActiveColumn> &active_cols);

} // namespace semantics
} // namespace rog_terrain_perception

#endif // ROG_TERRAIN_PERCEPTION__SEMANTICS__MULTI_LAYER_TRAVERSABILITY_HPP_
