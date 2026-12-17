#ifndef ROG_TERRAIN_PERCEPTION__SEMANTICS__COLUMN_FEATURES_HPP_
#define ROG_TERRAIN_PERCEPTION__SEMANTICS__COLUMN_FEATURES_HPP_

#include <cstdint>

namespace rog_terrain_perception
{
namespace semantics
{

// Fill small vertical gaps between occupied voxels in one column. A sparse
// 32-line / Mid-360 ring can leave a 1-3 voxel hole in a solid wall; closing
// those small holes keeps the wall "solid" without bridging the much larger
// hollow gap of a tunnel/overhead beam.
uint64_t closeVerticalMask(uint64_t mask, int nz, int max_gap_cells);

}  // namespace semantics
}  // namespace rog_terrain_perception

#endif  // ROG_TERRAIN_PERCEPTION__SEMANTICS__COLUMN_FEATURES_HPP_
