#ifndef ROG_TERRAIN_PERCEPTION__CORE__SLIDING_VOXEL_MAP_HPP_
#define ROG_TERRAIN_PERCEPTION__CORE__SLIDING_VOXEL_MAP_HPP_

#include <cstdint>
#include <vector>

#include "rog_terrain_perception/config/terrain_config.hpp"
#include "rog_terrain_perception/types/perception_types.hpp"

namespace rog_terrain_perception
{
namespace core
{

// Robocentric sliding map: geometry, log-odds map evidence, per-column
// occupancy/temporal state, and map-column snapshots.  The class owns the
// window and all evidence storage; it has no ROS dependencies.
class SlidingVoxelMap
{
public:
  void initialize(const TerrainConfig & config);

  int nx_{0}, ny_{0}, nz_{0};
  int half_nx_{0}, half_ny_{0};
  int origin_gx_{0}, origin_gy_{0}, origin_gz_{0};
  bool window_initialized_{false};
  double resolution_{0.05};
  double inv_resolution_{20.0};
  uint32_t frame_id_{1};

  std::vector<int16_t> log_odds_;
  std::vector<uint32_t> last_hit_frame_;
  std::vector<uint32_t> last_miss_frame_;
  std::vector<float> last_hit_time_;
  std::vector<float> last_miss_time_;
  std::vector<uint16_t> col_occ_count_;
  std::vector<uint8_t> obs_confirm_cnt_;
  std::vector<uint8_t> obs_active_;
  std::vector<uint8_t> obs_sem_;
  std::vector<float> obs_z_;
  std::vector<uint8_t> ov_confirm_cnt_;
  std::vector<uint8_t> ov_active_;
  std::vector<float> ov_z_;
  std::vector<int> wz_lut_;
  std::vector<double> z_world_lut_;
  std::vector<ColInfo> cols_;

  size_t colIndex(int gx, int gy) const;
  void clearVoxel(int gx, int gy, int gz);
  void clearSelfCylinder(double rx, double ry, double rz);
  void slideWindow(int new_gx, int new_gy, int new_gz);

private:
  static inline int wrapCoord(int v, int n)
  {
    const int r = v % n;
    return r < 0 ? r + n : r;
  }

  TerrainConfig config_;
};

}  // namespace core
}  // namespace rog_terrain_perception

#endif  // ROG_TERRAIN_PERCEPTION__CORE__SLIDING_VOXEL_MAP_HPP_
