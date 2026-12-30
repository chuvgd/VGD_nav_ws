#ifndef ROG_TERRAIN_PERCEPTION__SEMANTICS__COLUMN_FEATURES_HPP_
#define ROG_TERRAIN_PERCEPTION__SEMANTICS__COLUMN_FEATURES_HPP_

#include <cstdint>
#include "rog_terrain_perception/core/voxel_bitboard_map.hpp"

namespace rog_terrain_perception {
namespace semantics {

// Branchless SWAR vertical morphological closing on a 64-bit column occupancy
// bitboard.  Closes interior gaps of length <= max_gap_cells (e.g., 1-3 voxel
// ring holes on solid walls) without bridging real tunnel clearance gaps.
uint64_t closeVerticalMask(uint64_t mask, int nz, int max_gap_cells);

// Endpoints included. One occupied bin has no measurable vertical span.
struct OccupiedSpan {
  int lo, hi, count;
  float density() const {
    return hi == lo ? 0.f : static_cast<float>(count - 1) / (hi - lo);
  }
};
inline OccupiedSpan occupiedSpan(uint64_t hits) {
  if (!hits)
    return {0, 0, 0};
  return {__builtin_ctzll(hits), 63 - __builtin_clzll(hits),
          __builtin_popcountll(hits)};
}

inline bool hasFreshHit(const core::VoxelBitboardMap &map, size_t column) {
  for (uint64_t bits = map.col_occ_bits_[column]; bits; bits &= bits - 1) {
    const int zi = __builtin_ctzll(bits);
    if (map.voxels_[column * map.nz_ + map.wz_lut_[zi]].last_frame ==
        (0x80u | map.frame_tag_))
      return true;
  }
  return false;
}

// Ray-confirmed empty bins inside a sparsely occupied vertical span.
uint64_t sparseVerticalGaps(uint64_t hits, uint64_t free_bits);

// Physical support and reconstructed connectivity are distinct. Only the
// latter includes holes filled by morphological closing.
struct VerticalProfile {
  uint64_t connected;
  uint64_t paired_hits;
  bool has_sparse_gap;
};

VerticalProfile measureVerticalProfile(uint64_t hits, uint64_t free_bits,
                                       int nz, int max_gap_cells,
                                       int layer_limit);

} // namespace semantics
} // namespace rog_terrain_perception

#endif // ROG_TERRAIN_PERCEPTION__SEMANTICS__COLUMN_FEATURES_HPP_
