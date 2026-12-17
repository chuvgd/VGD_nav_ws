#ifndef ROG_TERRAIN_PERCEPTION__SEMANTICS__TERRAIN_PROJECTION_HPP_
#define ROG_TERRAIN_PERCEPTION__SEMANTICS__TERRAIN_PROJECTION_HPP_

#include <array>
#include <cstdint>
#include <vector>

#include "rog_terrain_perception/types/perception_types.hpp"
#include "rog_terrain_perception/types/semantic_types.hpp"

namespace rog_terrain_perception
{
namespace semantics
{

struct TerrainProjectionContext
{
  int nx{0};
  int ny{0};
  int origin_gx{0};
  int origin_gy{0};
  double resolution{0.05};
  double robot_x{0.0};
  double robot_y{0.0};
  double robot_z{0.0};
  double self_filter_radius{0.50};
  bool pub_ground{false};
  bool pub_overhead{false};
  bool pub_debug{false};

  const std::vector<ColInfo> * cols{nullptr};
  const std::vector<uint8_t> * active_obs_grid{nullptr};
  const std::vector<uint8_t> * obs_sem{nullptr};
  const std::vector<float> * obs_z{nullptr};
  const std::vector<uint8_t> * ov_active{nullptr};
  const std::vector<float> * ov_z{nullptr};

  std::vector<int8_t> * terrain_grid{nullptr};
  std::vector<Eigen::Vector3d> * ground_pts{nullptr};
  std::vector<Eigen::Vector3d> * obs_pts{nullptr};
  std::vector<Eigen::Vector3d> * overhead_pts{nullptr};
  std::vector<std::array<float, 4>> * debug_pts{nullptr};
};

// Build the 2D lethal-only OccupancyGrid buffer and the optional point clouds
// from the post-hysteresis temporal state.  No ROS message construction here.
void projectTerrain(const TerrainProjectionContext & ctx);

}  // namespace semantics
}  // namespace rog_terrain_perception

#endif  // ROG_TERRAIN_PERCEPTION__SEMANTICS__TERRAIN_PROJECTION_HPP_
