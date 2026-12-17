#include "rog_terrain_perception/semantics/temporal_filter.hpp"

#include <cmath>

namespace rog_terrain_perception
{
namespace semantics
{

namespace {
inline int wrapCoord(int v, int n)
{
  const int r = v % n;
  return r < 0 ? r + n : r;
}
}  // namespace

void applyTemporalFilter(const TemporalFilterContext & ctx)
{
  if (!ctx.sem_grid || !ctx.cols || !ctx.obs_confirm_cnt || !ctx.obs_active ||
    !ctx.obs_sem || !ctx.obs_z || !ctx.ov_confirm_cnt || !ctx.ov_active ||
    !ctx.ov_z || !ctx.active_obs_grid) {
    return;
  }
  const int nx = ctx.nx;
  const int ny = ctx.ny;
  const int origin_gx = ctx.origin_gx;
  const int origin_gy = ctx.origin_gy;
  const double resolution = ctx.resolution;
  const double r_x = ctx.robot_x;
  const double r_y = ctx.robot_y;
  const size_t ny_sz = static_cast<size_t>(ny);
  const double self_r_sq = ctx.self_filter_radius * ctx.self_filter_radius;
  const auto & sem_grid = *ctx.sem_grid;
  const auto & cols = *ctx.cols;
  auto & obs_confirm_cnt = *ctx.obs_confirm_cnt;
  auto & obs_active = *ctx.obs_active;
  auto & obs_sem = *ctx.obs_sem;
  auto & obs_z = *ctx.obs_z;
  auto & ov_confirm_cnt = *ctx.ov_confirm_cnt;
  auto & ov_active = *ctx.ov_active;
  auto & ov_z = *ctx.ov_z;
  auto & active_obs_grid = *ctx.active_obs_grid;
    // Stage 4a: Update per-column 2D Schmitt-trigger hysteresis (0..4,
    // activate at >=2, clear at ==0) for both lethal obstacles and
    // TUNNEL_OVERHEAD, unifying terrain_grid, obstacle_points, and layer_type.
    for (int ix = 0; ix < nx; ++ix) {
      const int gx = origin_gx + ix;
      const int wx_idx = wrapCoord(gx, nx);
      const double cell_wx = (static_cast<double>(gx) + 0.5) * resolution;
      const double rdx = cell_wx - r_x;
      const size_t row_off = static_cast<size_t>(ix) * ny_sz;
      const size_t ring_row_off = static_cast<size_t>(wx_idx) * ny_sz;

      for (int iy = 0; iy < ny; ++iy) {
        const int gy = origin_gy + iy;
        const int wy_idx = wrapCoord(gy, ny);
        const double cell_wy = (static_cast<double>(gy) + 0.5) * resolution;
        const double rdy = cell_wy - r_y;
        const size_t c_idx = row_off + static_cast<size_t>(iy);
        const size_t r_cidx = ring_row_off + static_cast<size_t>(wy_idx);

        const SemanticType sem = sem_grid[c_idx];
        const bool inside_self = (rdx * rdx + rdy * rdy) < self_r_sq;
        const bool raw_lethal =
            (!inside_self && (sem == SemanticType::BODY_OBSTACLE ||
                              sem == SemanticType::DROP_OFF ||
                              sem == SemanticType::STEEP_SLOPE));
        const bool raw_overhead =
            (!inside_self && sem == SemanticType::TUNNEL_OVERHEAD);

        // Obstacle Schmitt trigger (0..2, latch >=2, clear ==0)
        if (inside_self) {
          obs_confirm_cnt[r_cidx] = 0;
          obs_active[r_cidx] = 0;
        } else if (raw_lethal) {
          if (obs_confirm_cnt[r_cidx] < 2) {
            obs_confirm_cnt[r_cidx]++;
          }
          if (obs_confirm_cnt[r_cidx] >= 2) {
            obs_active[r_cidx] = 1;
          }
          obs_sem[r_cidx] = static_cast<uint8_t>(sem);
          obs_z[r_cidx] =
              (sem == SemanticType::BODY_OBSTACLE)
                  ? static_cast<float>(cols[c_idx].first_body_pt.z())
                  : static_cast<float>(cols[c_idx].z_surf + 0.12);
        } else {
          if (obs_confirm_cnt[r_cidx] > 0) {
            obs_confirm_cnt[r_cidx]--;
          }
          if (obs_confirm_cnt[r_cidx] == 0) {
            obs_active[r_cidx] = 0;
          }
        }

        // Overhead Schmitt trigger (0..2, latch >=2, clear ==0; suppressed
        // whenever column is an active obstacle or inside self-cylinder).
        if (inside_self || obs_active[r_cidx] != 0) {
          ov_confirm_cnt[r_cidx] = 0;
          ov_active[r_cidx] = 0;
        } else if (raw_overhead) {
          if (ov_confirm_cnt[r_cidx] < 2) {
            ov_confirm_cnt[r_cidx]++;
          }
          if (ov_confirm_cnt[r_cidx] >= 2) {
            ov_active[r_cidx] = 1;
          }
          ov_z[r_cidx] =
              static_cast<float>(cols[c_idx].first_overhead_pt.z());
        } else {
          if (ov_confirm_cnt[r_cidx] > 0) {
            ov_confirm_cnt[r_cidx]--;
          }
          if (ov_confirm_cnt[r_cidx] == 0) {
            ov_active[r_cidx] = 0;
          }
        }

        active_obs_grid[c_idx] = obs_active[r_cidx];
      }
    }

}

}  // namespace semantics
}  // namespace rog_terrain_perception
