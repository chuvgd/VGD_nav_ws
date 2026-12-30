#ifndef ROG_TERRAIN_PERCEPTION__SEMANTICS__SLOPE_DROP_HPP_
#define ROG_TERRAIN_PERCEPTION__SEMANTICS__SLOPE_DROP_HPP_

#include <cstdint>
#include <vector>

#include "rog_terrain_perception/config/terrain_config.hpp"
#include "rog_terrain_perception/types/layer_types.hpp"
#include "rog_terrain_perception/types/semantic_types.hpp"

namespace rog_terrain_perception {
namespace semantics {

struct SensorOrigin {
  double x{}, y{}, z{};
  bool valid{};
};

struct SlopeDropScratch {
  std::vector<double> z_smooth;
  std::vector<uint8_t> z_smooth_valid;
  std::vector<uint8_t> denoise_buf;
  // Previous estimated ground in world-grid coordinates, not window indices.
  std::vector<float> previous_ground;
  std::vector<float> previous_variance;
  int previous_x{}, previous_y{};
};

// Stage 4: Active-layer Gaussian edge-preserving smoothing + 8-direction
// cross-shadow drop-off lookahead + resolution-independent plane-fit slope
// (with continuous soft slope cost written into ActiveColumn::slope_cost) +
// denoising (TBB-parallel per row).
void classifySlopeDrop(int nx, int ny, int origin_gx, int origin_gy,
                       double resolution, double r_x, double r_y,
                       int slope_radius,
                       const std::vector<double> &nbr_dist_lut,
                       std::vector<ActiveColumn> &active_cols,
                       const TerrainConfig &cfg, SlopeDropScratch &scratch,
                       std::vector<SemanticType> &sem_grid,
                       const SensorOrigin &sensor = {});

} // namespace semantics
} // namespace rog_terrain_perception

#endif // ROG_TERRAIN_PERCEPTION__SEMANTICS__SLOPE_DROP_HPP_
