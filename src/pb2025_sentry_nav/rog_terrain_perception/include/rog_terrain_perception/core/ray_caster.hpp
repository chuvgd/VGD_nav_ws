#ifndef ROG_TERRAIN_PERCEPTION__CORE__RAY_CASTER_HPP_
#define ROG_TERRAIN_PERCEPTION__CORE__RAY_CASTER_HPP_

#include <cstdint>
#include <vector>

#include "rog_terrain_perception/core/voxel_bitboard_map.hpp"

namespace rog_terrain_perception {
namespace core {

struct RayEndpoint {
  double ex{0.0}, ey{0.0}, ez{0.0};
  int egx{0}, egy{0}, egz{0};
  bool has_in_grid_hit{false};
};

// Compact 4-byte packed miss key: (cidx << 6) | local_zi (6x smaller than
// storing cidx + vidx + local_zi separately; supports up to 67M columns).
using PackedRayMiss = uint32_t;

// Persistent per-pipeline scratch buffers for deterministic chunked parallel
// raycasting (avoids per-frame heap allocation in TBB workers).
struct RayCasterScratch {
  std::vector<std::vector<PackedRayMiss>> chunk_misses;
};

// Cast a single DDA ray sequentially and mutate `map` in place.
void castRayDDA(VoxelBitboardMap &map, double sx, double sy, double sz,
                double robot_z, double min_clearance, const RayEndpoint &ep,
                uint8_t frame_tag);

// Cast a batch of deduplicated rays (automatically uses TBB parallel_for when
// ROG_TERRAIN_USE_TBB is defined, `enable_parallel` is true, and batch >= 256).
void castRaysBatch(VoxelBitboardMap &map, double sx, double sy, double sz,
                   double robot_z, double min_clearance,
                   const std::vector<RayEndpoint> &endpoints, uint8_t frame_tag,
                   bool enable_parallel, RayCasterScratch *scratch = nullptr);

} // namespace core
} // namespace rog_terrain_perception

#endif // ROG_TERRAIN_PERCEPTION__CORE__RAY_CASTER_HPP_
