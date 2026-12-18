#include "rog_terrain_perception/semantics/column_classifier.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "rog_terrain_perception/semantics/column_features.hpp"

namespace rog_terrain_perception {
namespace semantics {

void classifyColumns(const ColumnProjectionContext &ctx,
                     const ColumnProjectionConfig &cfg,
                     std::vector<ColInfo> &cols) {
  if (!ctx.z_world_lut || !ctx.ground_valid || !ctx.ground_z_smooth) {
    return;
  }
  const int gap_cells =
      std::max(0, static_cast<int>(std::lround(cfg.gap_fill / ctx.resolution)));
  const auto &z_world_lut = *ctx.z_world_lut;
  const auto &ground_valid = *ctx.ground_valid;
  const auto &ground_z_smooth = *ctx.ground_z_smooth;

  for (int ix = 0; ix < ctx.nx; ++ix) {
    const size_t row_off =
        static_cast<size_t>(ix) * static_cast<size_t>(ctx.ny);
    for (int iy = 0; iy < ctx.ny; ++iy) {
      const size_t idx = row_off + static_cast<size_t>(iy);
      ColInfo &ci = cols[idx];
      if (!ci.valid || ci.occ_mask == 0) {
        continue;
      }
      const bool has_gref = ground_valid[idx] != 0;
      const double fallback_gz = has_gref
                                     ? ground_z_smooth[idx]
                                     : ((ci.z_low >= ctx.r_z + cfg.robot_height)
                                            ? ctx.r_z
                                            : std::min(ci.z_low, ctx.r_z));
      if (ci.known_count < cfg.min_observed) {
        // Low-evidence fallback: preserve the previous single-voxel-band
        // classification for columns whose observed voxel count is too low
        // for the column projection.  This used to be a separate per-voxel
        // loop in the Node.
        double plane_nz = 1.0;
        if (has_gref) {
          double gx_s = 0.0;
          double gy_s = 0.0;
          if (ix >= 2 && ix + 2 < ctx.nx) {
            const size_t xp =
                static_cast<size_t>(ix + 2) * static_cast<size_t>(ctx.ny) +
                static_cast<size_t>(iy);
            const size_t xm =
                static_cast<size_t>(ix - 2) * static_cast<size_t>(ctx.ny) +
                static_cast<size_t>(iy);
            if (ground_valid[xp] && ground_valid[xm] &&
                std::abs(ground_z_smooth[xp] - fallback_gz) <=
                    cfg.step_height_thresh * 1.5 &&
                std::abs(ground_z_smooth[xm] - fallback_gz) <=
                    cfg.step_height_thresh * 1.5) {
              gx_s = (ground_z_smooth[xp] - ground_z_smooth[xm]) /
                     (4.0 * ctx.resolution);
            }
          }
          if (iy >= 2 && iy + 2 < ctx.ny) {
            const size_t r =
                static_cast<size_t>(ix) * static_cast<size_t>(ctx.ny);
            const size_t yp = r + static_cast<size_t>(iy + 2);
            const size_t ym = r + static_cast<size_t>(iy - 2);
            if (ground_valid[yp] && ground_valid[ym] &&
                std::abs(ground_z_smooth[yp] - fallback_gz) <=
                    cfg.step_height_thresh * 1.5 &&
                std::abs(ground_z_smooth[ym] - fallback_gz) <=
                    cfg.step_height_thresh * 1.5) {
              gy_s = (ground_z_smooth[yp] - ground_z_smooth[ym]) /
                     (4.0 * ctx.resolution);
            }
          }
          const double g_tan_sq = gx_s * gx_s + gy_s * gy_s;
          if (g_tan_sq > 0.0 && g_tan_sq < 0.25) {
            plane_nz = 1.0 / std::sqrt(1.0 + g_tan_sq);
          }
        }
        bool found_surf = false;
        bool found_body = false;
        uint64_t m = ci.occ_mask;
        while (m != 0) {
          const int zi = __builtin_ctzll(m);
          m &= (m - 1);
          const double wz = z_world_lut[static_cast<size_t>(zi)];
          const double h_rel = (wz - fallback_gz) * plane_nz;
          if (h_rel >= -0.15 && h_rel < cfg.min_clearance) {
            found_surf = true;
          } else if (h_rel >= cfg.min_clearance && h_rel < cfg.robot_height) {
            if (!found_body) {
              ci.first_body_pt = Eigen::Vector3d(ci.wx, ci.wy, wz);
              found_body = true;
            }
          }
        }
        ci.has_surface = found_surf;
        ci.has_body_obs = found_body;
        continue;
      }

      const double gz = fallback_gz;
      const uint64_t closed = closeVerticalMask(ci.occ_mask, ctx.nz, gap_cells);
      if (closed == 0) {
        continue;
      }
      const int first_zi = __builtin_ctzll(closed);
      const int last_zi = 63 - __builtin_clzll(closed);
      const double z_low = z_world_lut[static_cast<size_t>(first_zi)];
      const double z_high = z_world_lut[static_cast<size_t>(last_zi)];
      const int occ_count = __builtin_popcountll(closed);
      const double height_delta = z_high - z_low;
      const double vertical_ratio =
          height_delta > 1e-6
              ? (std::max(0, occ_count - 1) * ctx.resolution) / height_delta
              : 0.0;

      int max_hole_cells = 0;
      {
        int run = 0;
        for (int zi = first_zi + 1; zi < last_zi; ++zi) {
          if ((closed & (uint64_t{1} << zi)) != 0) {
            run = 0;
          } else if (++run > max_hole_cells) {
            max_hole_cells = run;
          }
        }
      }
      const double max_hole = max_hole_cells * ctx.resolution;

      const double band_lo = gz + cfg.min_clearance;
      const double band_hi = gz + cfg.robot_height;
      int robot_band_occ = 0;
      int robot_band_known = 0;
      bool surface_here = false;
      double z_surf_new = 0.0;
      bool have_body = false;
      bool have_overhead = false;
      double first_body_z = gz;
      double first_overhead_z = z_high;
      for (int zi = first_zi; zi <= last_zi; ++zi) {
        const double wz = z_world_lut[static_cast<size_t>(zi)];
        const bool occ = (closed & (uint64_t{1} << zi)) != 0;
        const bool known = (ci.known_mask & (uint64_t{1} << zi)) != 0;
        if (known && wz >= band_lo && wz < band_hi) {
          robot_band_known++;
        }
        if (!occ) {
          continue;
        }
        if (!surface_here && wz >= gz - 0.15 && wz < band_lo) {
          surface_here = true;
          z_surf_new = wz;
        }
        if (wz >= band_lo && wz < band_hi) {
          robot_band_occ++;
          if (!have_body) {
            first_body_z = wz;
            have_body = true;
          }
        } else if (wz >= band_hi) {
          if (!have_overhead) {
            first_overhead_z = wz;
            have_overhead = true;
          }
        }
      }

      const bool above_robot = z_high > band_hi + 1e-6;
      const bool solid_vertical =
          (height_delta >= cfg.wall_height_delta_min) &&
          (vertical_ratio >= cfg.wall_occupancy_ratio_min) &&
          (max_hole < cfg.robot_height);
      const bool hollow = (height_delta >= cfg.robot_height) &&
                          (max_hole >= cfg.robot_height) &&
                          (vertical_ratio <= cfg.tunnel_occupancy_ratio_max) &&
                          !solid_vertical;

      const bool band_body = robot_band_occ > 0;
      const bool solid_body = solid_vertical && !hollow;
      const bool surface_body =
          !band_body && !solid_body && surface_here && above_robot && !hollow;
      const bool body = band_body || solid_body || surface_body;
      const bool overhead = !body && above_robot;
      ci.body_from_solid = solid_body;

      ci.occ_count = occ_count;
      ci.z_high = z_high;
      ci.height_delta = height_delta;
      ci.vertical_occ_ratio = vertical_ratio;
      ci.max_hole = max_hole;
      ci.robot_band_occ = robot_band_occ;
      ci.robot_band_known = robot_band_known;
      ci.has_surface = surface_here;
      if (surface_here) {
        ci.z_surf = z_surf_new;
      }
      ci.has_body_obs = body;
      ci.has_overhead = overhead;
      if (body) {
        // A solid/surface Body with no robot-band occupancy was previously
        // reported at the default ground height, which turned the local
        // ground/terrain under a high structure into a false low BODY.
        // Keep the class flags (so slope/STEEP semantics are unchanged) but
        // report the actual high point of the solid/surface structure.
        if (!band_body && solid_body) {
          first_body_z = ci.z_low;
        } else if (surface_body) {
          first_body_z = z_surf_new;
        }
        ci.first_body_pt = Eigen::Vector3d(ci.wx, ci.wy, first_body_z);
      }
      if (overhead) {
        ci.first_overhead_pt = Eigen::Vector3d(ci.wx, ci.wy, first_overhead_z);
      }
    }
  }
}

} // namespace semantics
} // namespace rog_terrain_perception
