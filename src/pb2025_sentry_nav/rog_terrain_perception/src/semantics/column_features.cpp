#include "rog_terrain_perception/semantics/column_features.hpp"

#include <algorithm>

namespace rog_terrain_perception {
namespace semantics {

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

} // namespace semantics
} // namespace rog_terrain_perception
