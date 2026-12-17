#ifndef ROG_TERRAIN_PERCEPTION__SEMANTICS__COLUMN_CLASSIFIER_HPP_
#define ROG_TERRAIN_PERCEPTION__SEMANTICS__COLUMN_CLASSIFIER_HPP_

#include <cstdint>
#include <vector>

#include "rog_terrain_perception/config/terrain_config.hpp"
#include "rog_terrain_perception/types/perception_types.hpp"

namespace rog_terrain_perception {
namespace semantics {

struct ColumnProjectionContext {
  int nx{0};
  int ny{0};
  int nz{0};
  double resolution{0.05};
  double r_z{0.0};
  const std::vector<double> *z_world_lut{nullptr};
  const std::vector<uint8_t> *ground_valid{nullptr};
  const std::vector<double> *ground_z_smooth{nullptr};
};

// Classify every observed XY column into surface / body obstacle / hollow
// overhead.  The 3D voxels are not modified: only the 2D semantic flags on the
// column are rewritten.  Columns with insufficient known structure are left
// untouched.
void classifyColumns(const ColumnProjectionContext &ctx,
                     const ColumnProjectionConfig &cfg,
                     std::vector<ColInfo> &cols);

} // namespace semantics
} // namespace rog_terrain_perception

#endif // ROG_TERRAIN_PERCEPTION__SEMANTICS__COLUMN_CLASSIFIER_HPP_
