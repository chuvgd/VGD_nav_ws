#ifndef ROG_TERRAIN_PERCEPTION__SEMANTICS__TEMPORAL_FILTER_HPP_
#define ROG_TERRAIN_PERCEPTION__SEMANTICS__TEMPORAL_FILTER_HPP_

#include <cstdint>
#include <vector>

#include "rog_terrain_perception/types/perception_types.hpp"
#include "rog_terrain_perception/types/semantic_types.hpp"

namespace rog_terrain_perception
{
namespace semantics
{

struct TemporalFilterContext
{
  int nx{0};
  int ny{0};
  int origin_gx{0};
  int origin_gy{0};
  double resolution{0.05};
  double robot_x{0.0};
  double robot_y{0.0};
  double self_filter_radius{0.50};

  const std::vector<SemanticType> * sem_grid{nullptr};
  const std::vector<ColInfo> * cols{nullptr};
  std::vector<uint8_t> * obs_confirm_cnt{nullptr};
  std::vector<uint8_t> * obs_active{nullptr};
  std::vector<uint8_t> * obs_sem{nullptr};
  std::vector<float> * obs_z{nullptr};
  std::vector<uint8_t> * ov_confirm_cnt{nullptr};
  std::vector<uint8_t> * ov_active{nullptr};
  std::vector<float> * ov_z{nullptr};
  std::vector<uint8_t> * active_obs_grid{nullptr};
};

// 2-frame Schmitt-trigger temporal filter for lethal obstacles and overhead,
// plus the self-robot mask.  State is explicitly passed in/out.
void applyTemporalFilter(const TemporalFilterContext & ctx);

}  // namespace semantics
}  // namespace rog_terrain_perception

#endif  // ROG_TERRAIN_PERCEPTION__SEMANTICS__TEMPORAL_FILTER_HPP_
