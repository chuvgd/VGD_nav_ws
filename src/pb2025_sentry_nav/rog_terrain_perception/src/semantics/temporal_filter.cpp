#include "rog_terrain_perception/semantics/temporal_filter.hpp"

#include <cmath>

#ifdef ROG_TERRAIN_USE_TBB
#include <tbb/parallel_for.h>
#endif

namespace rog_terrain_perception {
namespace semantics {

void applyTemporalFilter(core::VoxelBitboardMap &map, double r_x, double r_y,
                         double self_filter_radius, bool enable_parallel,
                         const std::vector<SemanticType> &sem_grid,
                         const std::vector<ActiveColumn> &active_cols,
                         std::vector<uint8_t> &active_obs_grid, double stamp,
                         double drop_hold_sec) {
  const int nx = map.nx_;
  const int ny = map.ny_;
  const size_t ny_sz = static_cast<size_t>(ny);
  const size_t total = static_cast<size_t>(nx) * ny_sz;
  if (sem_grid.size() < total || active_cols.size() < total) {
    return;
  }
  active_obs_grid.resize(total);

  const double res = map.resolution_;
  const double self_r_sq = self_filter_radius * self_filter_radius;

  // Read only the immutable evidence grid so row traversal order and
  // parallel scheduling cannot turn an isolated hit into a confirmed face.
  const auto coherentFace = [&](int x, int y, float z) {
    int support = 0;
    for (int u = std::max(0, x - 1); u <= std::min(nx - 1, x + 1); ++u)
      for (int v = std::max(0, y - 1); v <= std::min(ny - 1, y + 1); ++v) {
        const auto &n = active_cols[u * ny_sz + v];
        if (n.has_body_obs == ActiveColumn::DenseBody &&
            std::abs(n.body_z - z) <= map.resolution_z_ && ++support >= 3)
          return true;
      }
    return false;
  };

  // Per-column 2-frame Schmitt-trigger hysteresis (0..2, latch >=2, clear ==0)
  // for lethal obstacles and TUNNEL_OVERHEAD.  Each (ix, iy) maps to a unique
  // ring-buffer index (wx_idx, wy_idx), so rows are safely parallelizable.
  auto processRows = [&](int x_begin, int x_end) {
    for (int ix = x_begin; ix < x_end; ++ix) {
      const int gx = map.origin_gx_ + ix;
      const int wx_idx = core::VoxelBitboardMap::wrapCoord(gx, nx);
      const double cell_wx = (static_cast<double>(gx) + 0.5) * res;
      const double rdx = cell_wx - r_x;
      const double rdx_sq = rdx * rdx;
      const size_t row_off = static_cast<size_t>(ix) * ny_sz;
      const size_t ring_row_off = static_cast<size_t>(wx_idx) * ny_sz;

      for (int iy = 0; iy < ny; ++iy) {
        const int gy = map.origin_gy_ + iy;
        const int wy_idx = core::VoxelBitboardMap::wrapCoord(gy, ny);
        const double cell_wy = (static_cast<double>(gy) + 0.5) * res;
        const double rdy = cell_wy - r_y;
        const size_t c_idx = row_off + static_cast<size_t>(iy);
        const size_t r_cidx = ring_row_off + static_cast<size_t>(wy_idx);

        const SemanticType sem = sem_grid[c_idx];
        const bool inside_self = (rdx_sq + rdy * rdy) < self_r_sq;
        const bool raw_lethal =
            (!inside_self && (sem == SemanticType::BODY_OBSTACLE ||
                              sem == SemanticType::DROP_OFF ||
                              sem == SemanticType::STEEP_SLOPE));
        const bool raw_overhead =
            (!inside_self && sem == SemanticType::TUNNEL_OVERHEAD);

        // Ring-indexed history follows the lip as the window slides.
        // Do not extend a deadline from a held label or a different layer.
        auto &until = map.drop_until_[r_cidx];
        const auto &col = active_cols[c_idx];
        const bool changed_floor =
            col.has_surface && col.from_real_layer &&
            std::abs(col.surface_z + .12f - map.obs_z_[r_cidx]) >
                2 * map.resolution_z_;
        const bool hold = drop_hold_sec > 0. && until > stamp &&
                          map.obs_active_[r_cidx] && !changed_floor &&
                          !raw_overhead && !raw_lethal;
        if (hold) {
          active_obs_grid[c_idx] = 1;
          continue;
        }
        until = 0.;
        if (inside_self) {
          map.obs_confirm_cnt_[r_cidx] = 0;
          map.obs_active_[r_cidx] = 0;
        } else if (raw_lethal) {
          const bool stale =
              sem == SemanticType::BODY_OBSTACLE &&
              active_cols[c_idx].has_body_obs == ActiveColumn::CachedBody;
          // A measured vertical face has independent spatial support.
          // Keep the normal release hysteresis after this first observation.
          if (sem == SemanticType::BODY_OBSTACLE &&
              active_cols[c_idx].has_body_obs == ActiveColumn::DenseBody &&
              coherentFace(ix, iy, active_cols[c_idx].body_z)) {
            map.obs_confirm_cnt_[r_cidx] = 2;
          } else if (!stale && map.obs_confirm_cnt_[r_cidx] < 2) {
            map.obs_confirm_cnt_[r_cidx]++;
          }
          if (map.obs_confirm_cnt_[r_cidx] >= 2) {
            map.obs_active_[r_cidx] = 1;
          }
          if (sem == SemanticType::DROP_OFF && map.obs_active_[r_cidx] &&
              drop_hold_sec > 0.)
            until = stamp + drop_hold_sec;
          map.obs_sem_[r_cidx] = static_cast<uint8_t>(sem);
          map.obs_z_[r_cidx] = (sem == SemanticType::BODY_OBSTACLE)
                                   ? active_cols[c_idx].body_z
                                   : (active_cols[c_idx].surface_z + 0.12f);
        } else {
          if (map.obs_confirm_cnt_[r_cidx] > 0) {
            map.obs_confirm_cnt_[r_cidx]--;
          }
          if (map.obs_confirm_cnt_[r_cidx] == 0) {
            map.obs_active_[r_cidx] = 0;
          }
        }

        if (inside_self && map.ov_active_[r_cidx] &&
            stamp - map.ov_stamp_[r_cidx] < 1.5) {
          // Carry only confirmed beam observations through the self-filter
          // blind zone.
          map.ov_confirm_cnt_[r_cidx] = 0;
        } else if (inside_self || raw_lethal || map.obs_active_[r_cidx] != 0) {
          map.ov_confirm_cnt_[r_cidx] = 0;
          map.ov_active_[r_cidx] = 0;
        } else if (raw_overhead) {
          if (map.ov_confirm_cnt_[r_cidx] < 2) {
            map.ov_confirm_cnt_[r_cidx]++;
          }
          if (map.ov_confirm_cnt_[r_cidx] >= 2) {
            map.ov_active_[r_cidx] = 1;
          }
          map.ov_z_[r_cidx] = active_cols[c_idx].overhead_z;
          map.ov_stamp_[r_cidx] = stamp;
        } else {
          if (map.ov_confirm_cnt_[r_cidx] > 0) {
            map.ov_confirm_cnt_[r_cidx]--;
          }
          if (map.ov_confirm_cnt_[r_cidx] == 0) {
            map.ov_active_[r_cidx] = 0;
          }
        }

        active_obs_grid[c_idx] = map.obs_active_[r_cidx] || col.recalled_lip;
      }
    }
  };

#ifdef ROG_TERRAIN_USE_TBB
  if (enable_parallel && nx >= 64) {
    tbb::parallel_for(tbb::blocked_range<int>(0, nx, 16),
                      [&](const tbb::blocked_range<int> &r) {
                        processRows(r.begin(), r.end());
                      });
  } else
#else
  (void)enable_parallel;
#endif
  {
    processRows(0, nx);
  }
}

} // namespace semantics
} // namespace rog_terrain_perception
