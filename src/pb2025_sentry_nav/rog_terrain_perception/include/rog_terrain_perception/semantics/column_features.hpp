#ifndef ROG_TERRAIN_PERCEPTION__SEMANTICS__COLUMN_FEATURES_HPP_
#define ROG_TERRAIN_PERCEPTION__SEMANTICS__COLUMN_FEATURES_HPP_

#include <cstdint>

namespace rog_terrain_perception {
namespace semantics {

// Branchless SWAR vertical morphological closing on a 64-bit column occupancy
// bitboard.  Closes interior gaps of length <= max_gap_cells (e.g., 1-3 voxel
// ring holes on solid walls) without bridging real tunnel clearance gaps.
uint64_t closeVerticalMask(uint64_t mask, int nz, int max_gap_cells);

} // namespace semantics
} // namespace rog_terrain_perception

#endif // ROG_TERRAIN_PERCEPTION__SEMANTICS__COLUMN_FEATURES_HPP_
