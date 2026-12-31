#include "rog_terrain_perception/semantics/terrain_projection.hpp"

#include "rog_terrain_perception/semantics/column_features.hpp"
#include <algorithm>
#include <cstring>
#include <limits>

#include "rog_terrain_perception/types/semantic_types.hpp"

namespace rog_terrain_perception {
namespace semantics {

void projectTerrain(const core::VoxelBitboardMap &map,
                    const TerrainProjectionOptions &opts,
                    const std::vector<ActiveColumn> &active_cols,
                    const std::vector<uint8_t> &active_obs_grid,
                    std::vector<int8_t> &terrain_grid,
                    std::vector<Eigen::Vector3d> &ground_pts,
                    std::vector<Eigen::Vector3d> &obs_pts,
                    std::vector<Eigen::Vector3d> &overhead_pts,
                    std::vector<std::array<float, 4>> &debug_pts) {
  const int nx = map.nx_;
  const int ny = map.ny_;
  const size_t ny_sz = static_cast<size_t>(ny);
  const size_t total = static_cast<size_t>(nx) * ny_sz;
  if (active_cols.size() < total || active_obs_grid.size() < total) {
    return;
  }

  terrain_grid.resize(total);
  std::memset(terrain_grid.data(), -1, total);
  ground_pts.clear();
  obs_pts.clear();
  overhead_pts.clear();
  debug_pts.clear();

  const double res = map.resolution_;
  const double self_r_sq = opts.self_filter_radius * opts.self_filter_radius;
  const bool emit_soft = opts.enable_soft_slope_cost;

  for (int ix = 0; ix < nx; ++ix) {
    const int gx = map.origin_gx_ + ix;
    const int wx_idx = core::VoxelBitboardMap::wrapCoord(gx, nx);
    const double cell_wx = (static_cast<double>(gx) + 0.5) * res;
    const double rdx = cell_wx - opts.robot_x;
    const double rdx_sq = rdx * rdx;
    const size_t row_off = static_cast<size_t>(ix) * ny_sz;
    const size_t ring_row_off = static_cast<size_t>(wx_idx) * ny_sz;

    for (int iy = 0; iy < ny; ++iy) {
      const size_t c_idx = row_off + static_cast<size_t>(iy);
      const ActiveColumn &ac = active_cols[c_idx];
      const uint8_t raw_obs = active_obs_grid[c_idx];

      // Fast skip for completely empty untouched cells when not emitting free.
      if (!raw_obs && !ac.has_surface && !ac.has_overhead &&
          !opts.emit_free_cells) {
        const int gy = map.origin_gy_ + iy;
        const int wy_idx = core::VoxelBitboardMap::wrapCoord(gy, ny);
        if (map.ov_active_[ring_row_off + static_cast<size_t>(wy_idx)] == 0) {
          continue;
        }
      }

      const int gy = map.origin_gy_ + iy;
      const int wy_idx = core::VoxelBitboardMap::wrapCoord(gy, ny);
      const double cell_wy = (static_cast<double>(gy) + 0.5) * res;
      const double rdy = cell_wy - opts.robot_y;
      const size_t r_cidx = ring_row_off + static_cast<size_t>(wy_idx);
      const size_t grid_idx =
          static_cast<size_t>(iy) * static_cast<size_t>(nx) +
          static_cast<size_t>(ix);

      const bool inside_self = (rdx_sq + rdy * rdy) < self_r_sq;
      const bool recalled = ac.recalled_lip && !map.obs_active_[r_cidx];
      const float obstacle_z = recalled ? ac.body_z : map.obs_z_[r_cidx];
      bool confirmed_lethal =
          raw_obs && (recalled || !inside_self || map.drop_until_[r_cidx] > 0.);

      // Post-hysteresis 8-neighbor isolated-speck suppression.
      // Archived lips already passed the raw spatial filter in three
      // independent scans. Neighbouring voxels may have since decayed.
      if (confirmed_lethal && !ac.recalled_lip) {
        int active_nbr_cnt = 0;
        for (int dx = -1; dx <= 1 && active_nbr_cnt < 1; ++dx) {
          const int nix = ix + dx;
          if (nix < 0 || nix >= nx) {
            continue;
          }
          const size_t nrow = static_cast<size_t>(nix) * ny_sz;
          for (int dy = -1; dy <= 1; ++dy) {
            if (dx == 0 && dy == 0) {
              continue;
            }
            const int niy = iy + dy;
            if (niy < 0 || niy >= ny) {
              continue;
            }
            if (active_obs_grid[nrow + static_cast<size_t>(niy)] != 0) {
              ++active_nbr_cnt;
              break;
            }
          }
        }
        if (active_nbr_cnt < 1) {
          confirmed_lethal = false;
        }
      }

      // Self-zone memory is diagnostic only. Never clear obstacles from it.
      if (inside_self && opts.pub_overhead && map.ov_active_[r_cidx]) {
        overhead_pts.emplace_back(cell_wx, cell_wy, map.ov_z_[r_cidx]);
      }
      const bool confirmed_overhead =
          (!confirmed_lethal && !inside_self && map.ov_active_[r_cidx] != 0);

      SemanticType vis_sem = SemanticType::UNKNOWN;
      float z_vis = static_cast<float>(opts.robot_z + 0.03);
      uint8_t vis_soft = 0;

      if (confirmed_lethal) {
        terrain_grid[grid_idx] = 100;
        const double oz = obstacle_z;
        obs_pts.emplace_back(cell_wx, cell_wy, oz);

        const SemanticType latched =
            recalled ? SemanticType::DROP_OFF
                     : static_cast<SemanticType>(map.obs_sem_[r_cidx]);
        vis_sem = (latched == SemanticType::BODY_OBSTACLE ||
                   latched == SemanticType::DROP_OFF ||
                   latched == SemanticType::STEEP_SLOPE)
                      ? latched
                      : SemanticType::BODY_OBSTACLE;
        z_vis = static_cast<float>(oz + 0.03);
      } else if (confirmed_overhead) {
        if (ac.has_surface && emit_soft && ac.slope_cost > 0) {
          terrain_grid[grid_idx] = static_cast<int8_t>(ac.slope_cost);
        } else if (opts.emit_free_cells && !ac.recalled_beam) {
          terrain_grid[grid_idx] = 0;
        }
        const double ovz = static_cast<double>(map.ov_z_[r_cidx]);
        if (opts.pub_overhead) {
          overhead_pts.emplace_back(cell_wx, cell_wy, ovz);
        }
        if (ac.has_surface && opts.pub_ground) {
          ground_pts.emplace_back(cell_wx, cell_wy,
                                  static_cast<double>(ac.surface_z));
        }
        vis_sem = SemanticType::TUNNEL_OVERHEAD;
        z_vis = static_cast<float>(ovz);
      } else if (ac.has_surface) {
        if (!inside_self && emit_soft && ac.slope_cost > 0) {
          terrain_grid[grid_idx] = static_cast<int8_t>(ac.slope_cost);
          vis_soft = ac.slope_cost;
        } else if (opts.emit_free_cells) {
          terrain_grid[grid_idx] = 0;
        }
        if (opts.pub_ground) {
          ground_pts.emplace_back(cell_wx, cell_wy,
                                  static_cast<double>(ac.surface_z));
        }
        vis_sem = SemanticType::SURFACE;
        z_vis = ac.surface_z + 0.03f;
      } else if (opts.emit_free_cells && inside_self) {
        terrain_grid[grid_idx] = 0;
      }

      // All consumers use the same classification after temporal confirmation
      // and isolation filtering. Read the raw ring column, never filled gaps.
      if (opts.semantic_points && vis_sem != SemanticType::UNKNOWN) {
        const uint64_t hits = map.col_occ_bits_[r_cidx];
        const auto span = occupiedSpan(hits);
        const float missing = std::numeric_limits<float>::quiet_NaN();
        uint8_t flags = ac.from_real_layer && ac.has_surface
                            ? SemanticPoint::MeasuredGround
                            : 0;
        if ((confirmed_lethal && recalled) ||
            (confirmed_overhead && ac.recalled_beam))
          flags |= SemanticPoint::Recalled;
        if (hasFreshHit(map, r_cidx))
          flags |= SemanticPoint::FreshColumn;
        if (sparseVerticalGaps(hits, map.col_free_bits_[r_cidx]))
          flags |= SemanticPoint::RayGap;
        const float z = confirmed_lethal     ? obstacle_z
                        : confirmed_overhead ? map.ov_z_[r_cidx]
                                             : ac.surface_z;
        opts.semantic_points->push_back(
            {float(cell_wx), float(cell_wy), z,
             ac.has_surface ? ac.surface_z : missing,
             hits ? float(map.z_world_lut_[span.lo]) : missing,
             hits ? float(map.z_world_lut_[span.hi]) : missing, span.density(),
             static_cast<uint8_t>(vis_sem), terrain_grid[grid_idx],
             static_cast<uint8_t>(span.count), flags});
      }
      if (opts.pub_debug && vis_sem != SemanticType::UNKNOWN) {
        uint8_t r = 0, g = 0, b = 0;
        switch (vis_sem) {
        case SemanticType::SURFACE:
          if (vis_soft > 0) {
            // Smoothly tint navigable slopes from green -> warm yellow-green.
            const int t = std::min(100, static_cast<int>(vis_soft) * 2);
            r = static_cast<uint8_t>(40 + (180 * t) / 100);
            g = 215;
            b = 35;
          } else {
            r = 40;
            g = 220;
            b = 40;
          }
          break;
        case SemanticType::BODY_OBSTACLE:
          r = 240;
          g = 40;
          b = 40;
          break;
        case SemanticType::STEEP_SLOPE:
          r = 255;
          g = 90;
          b = 0;
          break;
        case SemanticType::TUNNEL_OVERHEAD:
          r = 40;
          g = 140;
          b = 255;
          break;
        case SemanticType::DROP_OFF:
          r = 255;
          g = 220;
          b = 0;
          break;
        default:
          break;
        }
        const uint32_t rgb_u32 = (static_cast<uint32_t>(r) << 16) |
                                 (static_cast<uint32_t>(g) << 8) |
                                 static_cast<uint32_t>(b);
        float rgb_f;
        std::memcpy(&rgb_f, &rgb_u32, sizeof(float));
        debug_pts.push_back({static_cast<float>(cell_wx),
                             static_cast<float>(cell_wy), z_vis, rgb_f});
      }
    }
  }
}

} // namespace semantics
} // namespace rog_terrain_perception
