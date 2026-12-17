#ifndef ROG_TERRAIN_PERCEPTION__CORE__GROUND_ESTIMATOR_HPP_
#define ROG_TERRAIN_PERCEPTION__CORE__GROUND_ESTIMATOR_HPP_

#include <cstdint>
#include <vector>

#include "rog_terrain_perception/types/perception_types.hpp"

namespace rog_terrain_perception {
namespace core {

struct GroundEstimationContext {
  int nx{0};
  int ny{0};
  int nz{0};
  int origin_gx{0};
  int origin_gy{0};
  int origin_gz{0};
  double resolution{0.05};
  double inv_resolution{20.0};
  double robot_x{0.0};
  double robot_y{0.0};
  double robot_z{0.0};
  double robot_height{0.235};
  double step_height_thresh{0.11};

  const std::vector<ColInfo> *cols{nullptr};
  const std::vector<int> *wz_lut{nullptr};
  const std::vector<double> *z_world_lut{nullptr};
  const std::vector<int16_t> *log_odds{nullptr};
  const std::vector<float> *last_miss_time{nullptr};
};

// Robot-seeded BFS ground reference + tunnel-gap interpolation + edge-
// preserving 3x3 smoothing.  Pure algorithm: all map geometry/evidence is
// passed through the context.
void estimateGround(const GroundEstimationContext &ctx,
                    std::vector<double> &ground_z,
                    std::vector<double> &ground_z_smooth,
                    std::vector<uint8_t> &ground_valid,
                    std::vector<uint8_t> &ground_gap_dist,
                    std::vector<int> &bfs_queue);

} // namespace core
} // namespace rog_terrain_perception

#endif // ROG_TERRAIN_PERCEPTION__CORE__GROUND_ESTIMATOR_HPP_
