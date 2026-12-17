#ifndef ROG_TERRAIN_PERCEPTION__SEMANTICS__SLOPE_DROP_HPP_
#define ROG_TERRAIN_PERCEPTION__SEMANTICS__SLOPE_DROP_HPP_

#include <array>
#include <cstdint>
#include <vector>

#include "rog_terrain_perception/types/perception_types.hpp"
#include "rog_terrain_perception/types/semantic_types.hpp"

namespace rog_terrain_perception
{
namespace semantics
{

struct SlopeDropConfig
{
  double max_slope_deg{22.0};
  double step_height_thresh{0.11};
  double max_drop_height{0.14};
  double drop_slope_tan{0.45};
  double drop_lookahead_dist{0.40};
  double terrain_analysis_max_range{3.2};
  double min_clearance{0.10};
  double self_filter_radius{0.50};
};

struct SlopeDropContext
{
  int nx{0};
  int ny{0};
  double resolution{0.05};
  double robot_x{0.0};
  double robot_y{0.0};
  const std::vector<ColInfo> * cols{nullptr};
  const std::vector<uint8_t> * ground_valid{nullptr};
  const std::vector<double> * ground_z_smooth{nullptr};
  const std::array<double, 49> * nbr_dist_lut{nullptr};
  std::vector<double> * z_smooth{nullptr};
  std::vector<uint8_t> * z_smooth_valid{nullptr};
  std::vector<SemanticType> * sem_grid{nullptr};
  std::vector<uint8_t> * scratch{nullptr};
};

// Surface smoothing + 8-direction drop lookahead + 7x7 slope fit + STEEP/DROP
// denoising.  Pure algorithm; no ROS dependencies.
void classifySlopeDrop(
  const SlopeDropContext & ctx,
  const SlopeDropConfig & cfg);

}  // namespace semantics
}  // namespace rog_terrain_perception

#endif  // ROG_TERRAIN_PERCEPTION__SEMANTICS__SLOPE_DROP_HPP_
