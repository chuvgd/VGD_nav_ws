#ifndef ROG_TERRAIN_PERCEPTION__CORE__RAY_VISIBILITY_HPP_
#define ROG_TERRAIN_PERCEPTION__CORE__RAY_VISIBILITY_HPP_

#include <cstdint>
#include <vector>

namespace rog_terrain_perception {
namespace core {

struct RayVisibilityConfig {
  int l_miss{20};
  int l_miss_ray{20};
  int l_min{-15};
  int l_occ_thresh{20};
  double min_clearance{0.10};
  double angular_clear_range{6.0};
  double angular_clear_margin{0.25};
  double angular_clear_min_age{0.40};
};

struct RayVisibilityContext {
  int nx{0};
  int ny{0};
  int nz{0};
  int origin_gx{0};
  int origin_gy{0};
  int origin_gz{0};
  double resolution{0.05};
  double inv_resolution{20.0};
  uint32_t frame_id{0};

  std::vector<int16_t> *log_odds{nullptr};
  std::vector<uint32_t> *last_hit_frame{nullptr};
  std::vector<uint32_t> *last_miss_frame{nullptr};
  std::vector<float> *last_hit_time{nullptr};
  std::vector<float> *last_miss_time{nullptr};
  std::vector<uint16_t> *col_occ_count{nullptr};
  std::vector<int> *wz_lut{nullptr};
  std::vector<double> *z_world_lut{nullptr};
  std::vector<float> *bin_max_range{nullptr};
};

bool computeAngularBin(double dx, double dy, double dz, double dist,
                       int kAzBins, int kElBins, double kElMinDeg,
                       double kElStepDeg, int &az_bin, int &el_bin);

void castRayDDA(const RayVisibilityContext &ctx, const RayVisibilityConfig &cfg,
                double sx, double sy, double sz, double ex, double ey,
                double ez, int egx, int egy, int egz, bool has_endpoint_hit,
                float cur_time_rel);

void clearDynamicObstaclesAngular(const RayVisibilityContext &ctx,
                                  const RayVisibilityConfig &cfg, double sx,
                                  double sy, double sz, double r_z,
                                  float cur_time_rel);

} // namespace core
} // namespace rog_terrain_perception

#endif // ROG_TERRAIN_PERCEPTION__CORE__RAY_VISIBILITY_HPP_
