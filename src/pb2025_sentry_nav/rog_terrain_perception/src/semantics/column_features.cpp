#include "rog_terrain_perception/semantics/column_features.hpp"

#include <algorithm>

namespace rog_terrain_perception {
namespace semantics {

// For a structured voxel column, H=(high-low)*dz and the number
// of interior occupied bins is popcount(hits)-2. Thus (n+1)*dz/H
// reduces to (popcount(hits)-1)/(high-low). Never count filled bins.
uint64_t sparseVerticalGaps(uint64_t hits, uint64_t free_bits) {
  if (!hits || !(hits & (hits - 1)))
    return 0;
  const int lo = __builtin_ctzll(hits);
  const int hi = 63 - __builtin_clzll(hits);
  if (2 * (__builtin_popcountll(hits) - 1) > hi - lo)
    return 0;
  const uint64_t span = (~uint64_t{0} << lo) & (~uint64_t{0} >> (63 - hi));
  const uint64_t gaps = span & free_bits & ~hits;
  // Require at least three consecutive observed free bins. A missing
  // sample alone, or one ray grazing a wall, is insufficient.
  const uint64_t middle = gaps & (gaps << 1) & (gaps >> 1);
  return middle | (middle << 1) | (middle >> 1);
}

uint64_t closeVerticalMask(uint64_t mask, int nz, int max_gap_cells) {
  if (mask == 0 || max_gap_cells <= 0 || nz <= 1) {
    return mask;
  }
  const uint64_t valid_mask =
      (nz >= 64) ? ~uint64_t{0} : ((uint64_t{1} << nz) - 1);
  mask &= valid_mask;
  uint64_t closed = mask;
  const int limit = std::min(max_gap_cells, nz - 2);
  // Branchless SWAR closing: for each gap length d, bits where both i and
  // i + d + 1 are set mark an interior gap spanning i+1 .. i+d.
  for (int d = 1; d <= limit; ++d) {
    const uint64_t pairs = mask & (mask >> (d + 1));
    if (pairs == 0) {
      continue;
    }
    for (int s = 1; s <= d; ++s) {
      closed |= (pairs << s);
    }
  }
  return closed & valid_mask;
}

VerticalProfile measureVerticalProfile(uint64_t hits, uint64_t free_bits,
                                       int nz, int max_gap_cells,
                                       int layer_limit) {
  const uint64_t closed = closeVerticalMask(hits, nz, max_gap_cells);
  const uint64_t gaps = free_bits ? sparseVerticalGaps(hits, free_bits) : 0;
  uint64_t connected = closed;
  if (gaps & closed) {
    const uint64_t split = closed & ~gaps;
    // A new separation must not push an upper deck out of storage.
    if (__builtin_popcountll(split & ~(split << 1)) <= layer_limit)
      connected = split;
  }
  return {connected, hits & (hits >> 1), gaps != 0};
}

} // namespace semantics
} // namespace rog_terrain_perception
