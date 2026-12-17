#include "rog_terrain_perception/semantics/column_features.hpp"

namespace rog_terrain_perception
{
namespace semantics
{

uint64_t closeVerticalMask(uint64_t mask, int nz, int max_gap_cells)
{
  if (mask == 0 || max_gap_cells <= 0 || nz <= 1) {
    return mask;
  }
  uint64_t closed = mask;
  int prev = -1;
  for (int zi = 0; zi < nz; ++zi) {
    if ((mask & (uint64_t{1} << zi)) == 0) {
      continue;
    }
    if (prev >= 0) {
      const int gap = zi - prev - 1;
      if (gap > 0 && gap <= max_gap_cells) {
        for (int j = prev + 1; j < zi; ++j) {
          closed |= (uint64_t{1} << j);
        }
      }
    }
    prev = zi;
  }
  return closed;
}

}  // namespace semantics
}  // namespace rog_terrain_perception
