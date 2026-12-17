#include "rog_terrain_perception/semantics/slope_drop.hpp"

#include <algorithm>
#include <cmath>

namespace rog_terrain_perception
{
namespace semantics
{

namespace {
constexpr int kSlopeRadius = 3;
constexpr int kSlopeSize = 2 * kSlopeRadius + 1;
}  // namespace

void classifySlopeDrop(
  const SlopeDropContext & ctx,
  const SlopeDropConfig & cfg)
{
  if (!ctx.cols || !ctx.ground_valid || !ctx.ground_z_smooth ||
    !ctx.nbr_dist_lut || !ctx.z_smooth || !ctx.z_smooth_valid ||
    !ctx.sem_grid || !ctx.scratch) {
    return;
  }
  const int nx = ctx.nx;
  const int ny = ctx.ny;
  const size_t ny_sz = static_cast<size_t>(ny);
  const size_t total_cols = static_cast<size_t>(nx) * static_cast<size_t>(ny);
  const double resolution = ctx.resolution;
  const double r_x = ctx.robot_x;
  const double r_y = ctx.robot_y;
  const auto & cols = *ctx.cols;
  const auto & ground_valid = *ctx.ground_valid;
  const auto & ground_z_smooth = *ctx.ground_z_smooth;
  const auto & nbr_dist_lut = *ctx.nbr_dist_lut;
  auto & z_smooth = *ctx.z_smooth;
  auto & z_smooth_valid = *ctx.z_smooth_valid;
  auto & sem_grid = *ctx.sem_grid;
  auto & scratch = *ctx.scratch;
  const double terrain_max_r_sq =
    cfg.terrain_analysis_max_range * cfg.terrain_analysis_max_range;
  const double max_slope_tan = std::tan(cfg.max_slope_deg * M_PI / 180.0);
  const double self_r_sq = cfg.self_filter_radius * cfg.self_filter_radius;
  const int max_look_steps = std::max(
    2, static_cast<int>(std::ceil(cfg.drop_lookahead_dist / resolution)));
  const double inv_resolution = 1.0 / resolution;

    // Stage 2.5: Edge-preserving 3x3 smoothed surface height for slope/drop-off
    std::fill(z_smooth_valid.begin(), z_smooth_valid.end(), 0);
    for (int ix = 0; ix < nx; ++ix) {
      const size_t row_off = static_cast<size_t>(ix) * ny_sz;
      for (int iy = 0; iy < ny; ++iy) {
        const size_t idx = row_off + static_cast<size_t>(iy);
        const ColInfo &ci = cols[idx];
        if (!ci.valid || !ci.has_surface || ci.has_body_obs) {
          continue;
        }
        const double z0 =
            ground_valid[idx] ? ground_z_smooth[idx] : ci.z_surf;
        double sum_z = 0.0;
        int cnt = 0;
        for (int dx = -1; dx <= 1; ++dx) {
          const int nix = ix + dx;
          if (nix < 0 || nix >= nx) {
            continue;
          }
          for (int dy = -1; dy <= 1; ++dy) {
            const int niy = iy + dy;
            if (niy < 0 || niy >= ny) {
              continue;
            }
            const size_t nidx =
                static_cast<size_t>(nix) * ny_sz + static_cast<size_t>(niy);
            const ColInfo &nci = cols[nidx];
            if (nci.valid && nci.has_surface && !nci.has_body_obs) {
              const double nz_v =
                  ground_valid[nidx] ? ground_z_smooth[nidx] : nci.z_surf;
              if (std::abs(nz_v - z0) < cfg.step_height_thresh) {
                sum_z += nz_v;
                cnt++;
              }
            }
          }
        }
        if (cnt >= 3) {
          z_smooth[idx] = sum_z / static_cast<double>(cnt);
          z_smooth_valid[idx] = 1;
        }
      }
    }

    // Stage 3: 8-direction cross-shadow drop-off lookahead + 7x7 outlier-
    // rejected plane-fit slope + unified self-robot filter.
    static constexpr int kDirs[8][2] = {{1, 0}, {-1, 0}, {0, 1},  {0, -1},
                                        {1, 1}, {1, -1}, {-1, 1}, {-1, -1}};

    std::fill(sem_grid.begin(), sem_grid.end(), SemanticType::UNKNOWN);

    for (int ix = 0; ix < nx; ++ix) {
      const size_t row_off = static_cast<size_t>(ix) * ny_sz;
      for (int iy = 0; iy < ny; ++iy) {
        const size_t c_idx = row_off + static_cast<size_t>(iy);
        const ColInfo &ci = cols[c_idx];
        if (!ci.valid) {
          continue;
        }

        const double wx = ci.wx;
        const double wy = ci.wy;
        const double rdx = wx - r_x;
        const double rdy = wy - r_y;
        const double r_dist_sq = rdx * rdx + rdy * rdy;
        const bool inside_self = r_dist_sq < self_r_sq;
        const bool within_terrain_range = r_dist_sq <= terrain_max_r_sq;

        const bool has_surface = ci.has_surface;
        const bool has_body_obs = (!inside_self && ci.has_body_obs);
        const bool has_overhead = ci.has_overhead;

        bool is_dropoff = false;
        bool is_steep_or_step = false;

        if (!inside_self && within_terrain_range && has_surface &&
            !has_body_obs && z_smooth_valid[c_idx]) {
          const double z_here = z_smooth[c_idx];

          // 3a: 8-direction cross-shadow drop-off lookahead (0.40m, capped at
          // 2.8m range and requiring supported lower target so 1-voxel outliers
          // on fast turns never trigger false DROP_OFF spikes).
          constexpr double kDropOffMaxRangeSq = 2.8 * 2.8;
          if (r_dist_sq <= kDropOffMaxRangeSq) {
            int dropoff_dirs = 0;
            for (int d = 0; d < 8; ++d) {
              const int ddx = kDirs[d][0];
              const int ddy = kDirs[d][1];
              const double step_len = (ddx != 0 && ddy != 0)
                                          ? (resolution * 1.41421356)
                                          : resolution;
              for (int k = 1; k <= max_look_steps; ++k) {
                const double dist = static_cast<double>(k) * step_len;
                if (dist > cfg.drop_lookahead_dist) {
                  break;
                }
                const int nix = ix + k * ddx;
                const int niy = iy + k * ddy;
                if (nix < 0 || nix >= nx || niy < 0 || niy >= ny) {
                  break;
                }
                const size_t n_idx =
                    static_cast<size_t>(nix) * ny_sz + static_cast<size_t>(niy);
                const ColInfo &nci = cols[n_idx];
                if (!nci.valid) {
                  continue; // Cross empty/shadow cells
                }
                // A drop-off must be measured to the neighbor's *surface*, not
                // to its lowest occupied voxel.  The latter is the lower tunnel
                // floor under an overhead beam and produced cross-level DROP
                // false positives.  Require an actual observed surface.
                if (!nci.has_surface) {
                  if (nci.has_body_obs &&
                      nci.first_body_pt.z() > z_here + cfg.min_clearance) {
                    break;
                  }
                  continue;
                }
                const double drop = z_here - nci.z_surf;
                if (drop >= cfg.max_drop_height &&
                    (drop / dist) >= cfg.drop_slope_tan) {
                  // Verify lower target is supported (>= 1 consistent neighbor)
                  bool lower_supported = false;
                  for (int sx_d = -1; sx_d <= 1 && !lower_supported; ++sx_d) {
                    const int anx = nix + sx_d;
                    if (anx < 0 || anx >= nx) {
                      continue;
                    }
                    const size_t arow = static_cast<size_t>(anx) * ny_sz;
                    for (int sy_d = -1; sy_d <= 1; ++sy_d) {
                      if (sx_d == 0 && sy_d == 0) {
                        continue;
                      }
                      const int any = niy + sy_d;
                      if (any < 0 || any >= ny) {
                        continue;
                      }
                      const ColInfo &aci =
                          cols[arow + static_cast<size_t>(any)];
                      if (aci.valid && aci.has_surface &&
                          std::abs(aci.z_surf - nci.z_surf) <= 0.10) {
                        lower_supported = true;
                        break;
                      }
                    }
                  }
                  if (lower_supported) {
                    dropoff_dirs++;
                  }
                  break;
                }
                if (nci.has_body_obs &&
                    nci.first_body_pt.z() > z_here + cfg.min_clearance) {
                  break;
                }
                if (nci.has_surface) {
                  break;
                }
              }
            }
            if (dropoff_dirs >= 2) {
              is_dropoff = true;
            }
          }

          // 3b: Crisp immediate step check + 7x7 outlier-rejected plane-fit
          // slope (skip under TUNNEL_OVERHEAD so ramp quantization under beams
          // never turns a tunnel floor into STEEP_SLOPE).
          if (!is_dropoff && !has_overhead) {
            int step_votes = 0;
            double sum_x = 0.0, sum_y = 0.0, sum_z = 0.0;
            double sum_xx = 0.0, sum_xy = 0.0, sum_yy = 0.0;
            double sum_xz = 0.0, sum_yz = 0.0;
            double z_patch_min = z_here;
            double z_patch_max = z_here;
            int fit_cnt = 0;

            for (int dx = -kSlopeRadius; dx <= kSlopeRadius; ++dx) {
              const int nix = ix + dx;
              if (nix < 0 || nix >= nx) {
                continue;
              }
              const double ox = static_cast<double>(dx) * resolution;
              const int lut_row = (dx + kSlopeRadius) * kSlopeSize;
              const size_t nrow_off = static_cast<size_t>(nix) * ny_sz;

              for (int dy = -kSlopeRadius; dy <= kSlopeRadius; ++dy) {
                const int niy = iy + dy;
                if (niy < 0 || niy >= ny) {
                  continue;
                }
                const size_t n_idx = nrow_off + static_cast<size_t>(niy);
                if (!z_smooth_valid[n_idx]) {
                  continue;
                }

                const double nz_val = z_smooth[n_idx];
                const double dz = nz_val - z_here;

                if (dx != 0 || dy != 0) {
                  const double dist_xy = nbr_dist_lut[static_cast<size_t>(
                      lut_row + dy + kSlopeRadius)];
                  if (dist_xy <= 0.11 && dz >= cfg.step_height_thresh) {
                    step_votes++;
                  }
                }

                // Reject curb/wall-base outliers (> cfg.step_height_thresh) from
                // the 7x7 plane fit so corridor floors stay flat.
                if (std::abs(dz) <= cfg.step_height_thresh) {
                  const double oy = static_cast<double>(dy) * resolution;
                  sum_x += ox;
                  sum_y += oy;
                  sum_z += dz;
                  sum_xx += ox * ox;
                  sum_xy += ox * oy;
                  sum_yy += oy * oy;
                  sum_xz += ox * dz;
                  sum_yz += oy * dz;
                  if (nz_val < z_patch_min) {
                    z_patch_min = nz_val;
                  }
                  if (nz_val > z_patch_max) {
                    z_patch_max = nz_val;
                  }
                  fit_cnt++;
                }
              }
            }

            if (step_votes >= 2) {
              is_steep_or_step = true;
            } else if (fit_cnt >= 14 && (z_patch_max - z_patch_min) >= 0.12) {
              const double inv_n = 1.0 / static_cast<double>(fit_cnt);
              const double mx = sum_x * inv_n;
              const double my = sum_y * inv_n;
              const double mz = sum_z * inv_n;
              const double cxx = sum_xx - sum_x * mx;
              const double cxy = sum_xy - sum_x * my;
              const double cyy = sum_yy - sum_y * my;
              const double cxz = sum_xz - sum_x * mz;
              const double cyz = sum_yz - sum_y * mz;
              const double det = cxx * cyy - cxy * cxy;
              if (cxx > 1e-4 && cyy > 1e-4 && det > 1e-5) {
                const double gx = (cyy * cxz - cxy * cyz) / det;
                const double gy = (cxx * cyz - cxy * cxz) / det;
                const double slope_tan = std::sqrt(gx * gx + gy * gy);
                if (slope_tan > max_slope_tan * 1.15) {
                  if (mz < -0.04 && slope_tan >= cfg.drop_slope_tan) {
                    is_dropoff = true;
                  } else {
                    is_steep_or_step = true;
                  }
                }
              }
            }
          }
        }

        if (has_body_obs) {
          sem_grid[c_idx] = SemanticType::BODY_OBSTACLE;
        } else if (has_overhead) {
          sem_grid[c_idx] = is_dropoff ? SemanticType::DROP_OFF
                                        : SemanticType::TUNNEL_OVERHEAD;
        } else if (is_dropoff) {
          sem_grid[c_idx] = SemanticType::DROP_OFF;
        } else if (is_steep_or_step) {
          sem_grid[c_idx] = SemanticType::STEEP_SLOPE;
        } else if (has_surface) {
          sem_grid[c_idx] = SemanticType::SURFACE;
        }
      }
    }

    // Stage 3.5: 1-pass morphological filter on STEEP_SLOPE (>=2) and DROP_OFF
    // (>=3) — eliminates isolated specks and 2-cell noise pairs on fast turns.
    auto denoiseClass = [&](SemanticType target_sem, int min_nbrs) {
      for (size_t i = 0; i < total_cols; ++i) {
        scratch[i] = (sem_grid[i] == target_sem) ? 1 : 0;
      }
      for (int ix = 0; ix < nx; ++ix) {
        const size_t row_off = static_cast<size_t>(ix) * ny_sz;
        for (int iy = 0; iy < ny; ++iy) {
          const size_t idx = row_off + static_cast<size_t>(iy);
          if (!scratch[idx]) {
            continue;
          }
          int nbr_same = 0;
          for (int dx = -1; dx <= 1; ++dx) {
            const int nix = ix + dx;
            if (nix < 0 || nix >= nx) {
              continue;
            }
            for (int dy = -1; dy <= 1; ++dy) {
              if (dx == 0 && dy == 0) {
                continue;
              }
              const int niy = iy + dy;
              if (niy < 0 || niy >= ny) {
                continue;
              }
              if (scratch[static_cast<size_t>(nix) * ny_sz +
                                static_cast<size_t>(niy)]) {
                nbr_same++;
              }
            }
          }
          if (nbr_same < min_nbrs) {
            sem_grid[idx] = SemanticType::SURFACE;
          }
        }
      }
    };
    denoiseClass(SemanticType::STEEP_SLOPE, 2);
    denoiseClass(SemanticType::DROP_OFF, 3);

}

}  // namespace semantics
}  // namespace rog_terrain_perception
