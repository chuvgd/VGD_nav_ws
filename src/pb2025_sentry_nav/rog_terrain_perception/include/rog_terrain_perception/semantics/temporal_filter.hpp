#ifndef ROG_TERRAIN_PERCEPTION__SEMANTICS__TEMPORAL_FILTER_HPP_
#define ROG_TERRAIN_PERCEPTION__SEMANTICS__TEMPORAL_FILTER_HPP_

#include <cstdint>
#include <vector>

#include "rog_terrain_perception/core/voxel_bitboard_map.hpp"
#include "rog_terrain_perception/types/layer_types.hpp"
#include "rog_terrain_perception/types/semantic_types.hpp"

namespace rog_terrain_perception {
namespace semantics {

// Stage 5: 2-frame Schmitt-trigger hysteresis (0..2, latch >=2, clear ==0)
// for lethal obstacles and overhead structures, plus self-robot footprint mask
// (TBB-parallel per row when enabled).
void applyTemporalFilter(core::VoxelBitboardMap &map, double r_x, double r_y,
                         double self_filter_radius, bool enable_parallel,
                         const std::vector<SemanticType> &sem_grid,
                         const std::vector<ActiveColumn> &active_cols,
                         std::vector<uint8_t> &active_obs_grid,
                         double stamp = 0.0, double drop_hold_sec = 0.0);

} // namespace semantics
} // namespace rog_terrain_perception

#endif // ROG_TERRAIN_PERCEPTION__SEMANTICS__TEMPORAL_FILTER_HPP_
