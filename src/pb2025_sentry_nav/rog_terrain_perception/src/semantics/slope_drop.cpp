#include "rog_terrain_perception/semantics/slope_drop.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>

#ifdef ROG_TERRAIN_USE_TBB
#include <tbb/parallel_for.h>
#endif

namespace rog_terrain_perception {
namespace semantics {

void classifySlopeDrop(int nx, int ny, int origin_gx, int origin_gy,
                       double resolution, double r_x, double r_y,
                       int slope_radius,
                       const std::vector<double> &nbr_dist_lut,
                       std::vector<ActiveColumn> &active_cols,
                       const TerrainConfig &cfg, SlopeDropScratch &scratch,
                       std::vector<SemanticType> &sem_grid) {
  if (nx <= 0 || ny <= 0) {
    return;
  }
  const int sr = std::max(1, slope_radius);
  const int slope_size = 2 * sr + 1;
  const size_t ny_sz = static_cast<size_t>(ny);
  const size_t total = static_cast<size_t>(nx) * ny_sz;
  if (active_cols.size() < total ||
      nbr_dist_lut.size() <
          static_cast<size_t>(slope_size) * static_cast<size_t>(slope_size)) {
    return;
  }

  scratch.z_smooth.resize(total);
  scratch.z_smooth_valid.resize(total);
  std::memset(scratch.z_smooth_valid.data(), 0, total);
  scratch.denoise_buf.resize(total);
  sem_grid.assign(total, SemanticType::UNKNOWN);

  const double terrain_max_r_sq =
      cfg.terrain_analysis_max_range * cfg.terrain_analysis_max_range;
  const double max_slope_tan = std::tan(cfg.max_slope_deg * M_PI / 180.0);
  const double z_quantum = cfg.resolution_z > 0 ? cfg.resolution_z : resolution;
  const double soft_start_deg =
      std::clamp(cfg.soft_slope_start_deg, 0.5, cfg.max_slope_deg - 0.5);
  const double soft_start_tan = std::tan(soft_start_deg * M_PI / 180.0);
  const double inv_soft_span =
      1.0 / std::max(1e-4, max_slope_tan - soft_start_tan);
  const int soft_max_cost = std::clamp(cfg.soft_slope_max_cost, 1, 99);
  const bool emit_soft_cost = cfg.enable_soft_slope_cost;

  const double self_r_sq = cfg.self_filter_radius * cfg.self_filter_radius;
  const int max_look_steps = std::max(
      2, static_cast<int>(std::ceil(cfg.drop_lookahead_dist / resolution)));

  // Resolution-independent thresholds (works seamlessly at 2.5cm and 5cm).
  const double step_max_dist = std::max(0.115, 2.25 * resolution);
  const int min_fit_cnt =
      std::max(6, static_cast<int>(std::round(0.28 * slope_size * slope_size)));
  const double patch_width = 2.0 * static_cast<double>(sr) * resolution;
  // Separate vertical span thresholds:
  // - Lethal STEEP_SLOPE / DROP_OFF requires a genuine multi-voxel elevation
  //   span (~0.097m @ 5cm) so 1-voxel LiDAR floor quantization noise (0.05m)
  //   can never trigger false lethal walls inside narrow tunnels.
  // - Non-lethal soft slope cost uses a lower span (~0.051m) to smoothly score
  //   navigable 12..22 deg ramps.
  const double min_patch_span_steep =
      std::min(0.12, std::max(0.085, patch_width * max_slope_tan * 0.80));
  const double min_patch_span_soft =
      std::min(min_patch_span_steep,
               std::max(0.04, patch_width * soft_start_tan * 0.80));
  const double fit_slope_guard = std::max(max_slope_tan * 1.5, 0.75);

  // Pass 1: Gaussian 3x3 edge-preserving smoothing (center=4, axial=2, diag=1)
  // on real observed active surfaces.  Reduces 5cm Z-quantization staircase
  // ripple on diagonal ramps while keeping sharp step edges intact.
  static constexpr double kGaussW[3][3] = {
      {1.0, 2.0, 1.0}, {2.0, 4.0, 2.0}, {1.0, 2.0, 1.0}};

  auto smoothRows = [&](int x_begin, int x_end) {
    for (int ix = x_begin; ix < x_end; ++ix) {
      const size_t row_off = static_cast<size_t>(ix) * ny_sz;
      for (int iy = 0; iy < ny; ++iy) {
        const size_t idx = row_off + static_cast<size_t>(iy);
        const ActiveColumn &ac = active_cols[idx];
        if (!ac.has_surface || ac.has_body_obs) {
          continue;
        }
        const double z0 = static_cast<double>(ac.surface_z);
        double sum_wz = 0.0;
        double sum_w = 0.0;
        int cnt = 0;
        for (int dx = -1; dx <= 1; ++dx) {
          const int nix = ix + dx;
          if (nix < 0 || nix >= nx) {
            continue;
          }
          const size_t nrow = static_cast<size_t>(nix) * ny_sz;
          for (int dy = -1; dy <= 1; ++dy) {
            const int niy = iy + dy;
            if (niy < 0 || niy >= ny) {
              continue;
            }
            const ActiveColumn &nac =
                active_cols[nrow + static_cast<size_t>(niy)];
            if (nac.has_surface && !nac.has_body_obs) {
              const double nz_v = static_cast<double>(nac.surface_z);
              if (std::abs(nz_v - z0) <= cfg.step_height_thresh) {
                const double w = kGaussW[dx + 1][dy + 1];
                sum_wz += w * nz_v;
                sum_w += w;
                ++cnt;
              }
            }
          }
        }
        if (cnt >= 3 && sum_w > 0.0) {
          scratch.z_smooth[idx] = sum_wz / sum_w;
          scratch.z_smooth_valid[idx] = 1;
        }
      }
    }
  };

#ifdef ROG_TERRAIN_USE_TBB
  if (cfg.enable_parallel && nx >= 64) {
    tbb::parallel_for(tbb::blocked_range<int>(0, nx, 16),
                      [&](const tbb::blocked_range<int> &r) {
                        smoothRows(r.begin(), r.end());
                      });
  } else
#endif
  {
    smoothRows(0, nx);
  }

  // Pass 2: 8-direction cross-shadow drop-off + adaptive plane-fit slope +
  // continuous soft traversal cost (1..soft_slope_max_cost).
  static constexpr int kDirs[8][2] = {{1, 0}, {-1, 0}, {0, 1},  {0, -1},
                                      {1, 1}, {1, -1}, {-1, 1}, {-1, -1}};
  std::atomic<bool> any_steep{false};
  std::atomic<bool> any_dropoff{false};

  auto classifyRows = [&](int x_begin, int x_end) {
    bool local_steep = false;
    bool local_dropoff = false;
    for (int ix = x_begin; ix < x_end; ++ix) {
      const double wx =
          (static_cast<double>(origin_gx + ix) + 0.5) * resolution;
      const double rdx = wx - r_x;
      const double rdx_sq = rdx * rdx;
      const size_t row_off = static_cast<size_t>(ix) * ny_sz;
      for (int iy = 0; iy < ny; ++iy) {
        const size_t c_idx = row_off + static_cast<size_t>(iy);
        ActiveColumn &ac = active_cols[c_idx];
        if (!ac.valid && !ac.has_surface) {
          continue;
        }

        const double wy =
            (static_cast<double>(origin_gy + iy) + 0.5) * resolution;
        const double rdy = wy - r_y;
        const double r_dist_sq = rdx_sq + rdy * rdy;
        const bool inside_self = (r_dist_sq < self_r_sq);
        const bool within_terrain_range = (r_dist_sq <= terrain_max_r_sq);

        const bool has_surface = (ac.has_surface != 0);
        const bool has_body_obs = (!inside_self && ac.has_body_obs != 0);
        const bool has_overhead = (ac.has_overhead != 0);

        bool is_dropoff = false;
        bool is_steep_or_step = false;
        uint8_t soft_cost = 0;

        if (!inside_self && within_terrain_range && has_surface &&
            !has_body_obs && scratch.z_smooth_valid[c_idx]) {
          const double z_here = scratch.z_smooth[c_idx];

          // 2a: 8-direction cross-shadow drop-off lookahead.
          int dropoff_dirs = 0;
          for (int d = 0; d < 8; ++d) {
            const int ddx = kDirs[d][0];
            const int ddy = kDirs[d][1];
            const double step_len =
                (ddx != 0 && ddy != 0) ? (resolution * 1.41421356) : resolution;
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
              const ActiveColumn &nac = active_cols[n_idx];
              if (!nac.valid && !nac.has_surface) {
                continue;
              }
              if (!nac.has_surface && (!nac.observed || nac.has_body_obs)) {
                if (nac.has_body_obs && static_cast<double>(nac.body_z) >
                                            z_here + cfg.min_clearance) {
                  break;
                }
                continue;
              }
              const double n_z = !nac.has_surface ? nac.observed_z
                                 : scratch.z_smooth_valid[n_idx]
                                     ? scratch.z_smooth[n_idx]
                                     : static_cast<double>(nac.surface_z);
              const double drop = z_here - n_z;
              if (drop >= cfg.max_drop_height &&
                  (drop / dist) >= cfg.drop_slope_tan) {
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
                    const size_t a_idx = arow + static_cast<size_t>(any);
                    const ActiveColumn &aac = active_cols[a_idx];
                    if (aac.has_surface ||
                        (aac.observed && !aac.has_body_obs)) {
                      const double a_z =
                          !aac.has_surface ? aac.observed_z
                          : scratch.z_smooth_valid[a_idx]
                              ? scratch.z_smooth[a_idx]
                              : static_cast<double>(aac.surface_z);
                      if (std::abs(a_z - n_z) <= 0.10) {
                        lower_supported = true;
                        break;
                      }
                    }
                  }
                }
                if (lower_supported) {
                  ++dropoff_dirs;
                }
                break;
              }
              break;
            }
          }
          if (dropoff_dirs >= 2) {
            is_dropoff = true;
          }

          // 2b: Immediate step check + adaptive plane-fit slope.
          // Runs on real observed active surfaces even under overhead beams so
          // unnavigable >max_slope_deg slopes beneath arches are still caught,
          // while gentle navigable ramps (<max_slope_deg) remain
          // TUNNEL_OVERHEAD (with smooth soft slope cost in OccupancyGrid).
          if (!is_dropoff) {
            int step_votes = 0;
            int ledge_votes = 0;
            double sum_x = 0.0, sum_y = 0.0, sum_z = 0.0;
            double sum_xx = 0.0, sum_xy = 0.0, sum_yy = 0.0;
            double sum_xz = 0.0, sum_yz = 0.0;
            double z_patch_min = z_here;
            double z_patch_max = z_here;
            int fit_cnt = 0;

            for (int dx = -sr; dx <= sr; ++dx) {
              const int nix = ix + dx;
              if (nix < 0 || nix >= nx) {
                continue;
              }
              const double ox = static_cast<double>(dx) * resolution;
              const int lut_row = (dx + sr) * slope_size;
              const size_t nrow_off = static_cast<size_t>(nix) * ny_sz;

              for (int dy = -sr; dy <= sr; ++dy) {
                const int niy = iy + dy;
                if (niy < 0 || niy >= ny) {
                  continue;
                }
                const size_t n_idx = nrow_off + static_cast<size_t>(niy);
                if (!scratch.z_smooth_valid[n_idx]) {
                  continue;
                }

                const double nz_val = scratch.z_smooth[n_idx];
                const double dz = nz_val - z_here;
                const double dist_xy =
                    nbr_dist_lut[static_cast<size_t>(lut_row + dy + sr)];

                if (dx != 0 || dy != 0) {
                  // Also mark the measured high side of an abrupt curb. Compare
                  // raw heights so smoothing cannot erase a short vertical
                  // face.
                  const double rise =
                      ac.surface_z - active_cols[n_idx].surface_z;
                  if (dist_xy <= step_max_dist &&
                      rise >= cfg.step_height_thresh &&
                      rise > dist_xy * max_slope_tan + z_quantum + 1e-4) {
                    ++ledge_votes;
                  }
                  if (dist_xy <= step_max_dist &&
                      dz >= cfg.step_height_thresh) {
                    ++step_votes;
                  }
                }

                const double fit_dz_limit =
                    std::max(cfg.step_height_thresh, dist_xy * fit_slope_guard);
                if (std::abs(dz) <= fit_dz_limit) {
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
                  ++fit_cnt;
                }
              }
            }

            const double z_patch_span = z_patch_max - z_patch_min;
            const double req_span =
                emit_soft_cost ? min_patch_span_soft : min_patch_span_steep;
            if (step_votes >= 2 || ledge_votes >= 2) {
              is_steep_or_step = true;
            } else if (fit_cnt >= min_fit_cnt && z_patch_span >= req_span) {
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
                if (slope_tan > max_slope_tan &&
                    z_patch_span >= min_patch_span_steep) {
                  if (mz < -0.04 && slope_tan >= cfg.drop_slope_tan) {
                    is_dropoff = true;
                  } else {
                    is_steep_or_step = true;
                  }
                } else if (emit_soft_cost && slope_tan > soft_start_tan) {
                  const double u = std::clamp(
                      (slope_tan - soft_start_tan) * inv_soft_span, 0.0, 1.0);
                  const double shaped = 0.35 * u + 0.65 * u * u;
                  const int mapped = static_cast<int>(
                      std::lround(1.0 + shaped * (soft_max_cost - 1)));
                  soft_cost = static_cast<uint8_t>(
                      std::clamp(mapped, 1, soft_max_cost));
                }
              }
            }
          }
        }

        ac.slope_cost = soft_cost;
        if (has_body_obs) {
          sem_grid[c_idx] = SemanticType::BODY_OBSTACLE;
        } else if (is_dropoff) {
          sem_grid[c_idx] = SemanticType::DROP_OFF;
          local_dropoff = true;
        } else if (is_steep_or_step) {
          sem_grid[c_idx] = SemanticType::STEEP_SLOPE;
          local_steep = true;
        } else if (has_overhead) {
          sem_grid[c_idx] = SemanticType::TUNNEL_OVERHEAD;
        } else if (has_surface) {
          sem_grid[c_idx] = SemanticType::SURFACE;
        }
      }
    }
    if (local_steep) {
      any_steep.store(true, std::memory_order_relaxed);
    }
    if (local_dropoff) {
      any_dropoff.store(true, std::memory_order_relaxed);
    }
  };

#ifdef ROG_TERRAIN_USE_TBB
  if (cfg.enable_parallel && nx >= 64) {
    tbb::parallel_for(tbb::blocked_range<int>(0, nx, 16),
                      [&](const tbb::blocked_range<int> &r) {
                        classifyRows(r.begin(), r.end());
                      });
  } else
#endif
  {
    classifyRows(0, nx);
  }

  // Pass 3: 1-pass morphological denoising on STEEP_SLOPE (>=2) & DROP_OFF
  // (>=2), skipped entirely when a class is absent and TBB-parallelized when
  // present.
  auto denoiseClass = [&](SemanticType target_sem, int min_nbrs) {
    auto fillMaskRows = [&](int x_begin, int x_end) {
      for (int ix = x_begin; ix < x_end; ++ix) {
        const size_t row_off = static_cast<size_t>(ix) * ny_sz;
        for (int iy = 0; iy < ny; ++iy) {
          const size_t idx = row_off + static_cast<size_t>(iy);
          scratch.denoise_buf[idx] = (sem_grid[idx] == target_sem) ? 1 : 0;
        }
      }
    };
    auto filterRows = [&](int x_begin, int x_end) {
      for (int ix = x_begin; ix < x_end; ++ix) {
        const size_t row_off = static_cast<size_t>(ix) * ny_sz;
        for (int iy = 0; iy < ny; ++iy) {
          const size_t idx = row_off + static_cast<size_t>(iy);
          if (!scratch.denoise_buf[idx]) {
            continue;
          }
          int nbr_same = 0;
          for (int dx = -1; dx <= 1; ++dx) {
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
              if (scratch.denoise_buf[nrow + static_cast<size_t>(niy)]) {
                ++nbr_same;
              }
            }
          }
          if (nbr_same < min_nbrs) {
            sem_grid[idx] = active_cols[idx].has_overhead
                                ? SemanticType::TUNNEL_OVERHEAD
                                : SemanticType::SURFACE;
            active_cols[idx].slope_cost = 0;
          }
        }
      }
    };

#ifdef ROG_TERRAIN_USE_TBB
    if (cfg.enable_parallel && nx >= 64) {
      tbb::parallel_for(tbb::blocked_range<int>(0, nx, 16),
                        [&](const tbb::blocked_range<int> &r) {
                          fillMaskRows(r.begin(), r.end());
                        });
      tbb::parallel_for(tbb::blocked_range<int>(0, nx, 16),
                        [&](const tbb::blocked_range<int> &r) {
                          filterRows(r.begin(), r.end());
                        });
    } else
#endif
    {
      fillMaskRows(0, nx);
      filterRows(0, nx);
    }
  };

  if (any_steep.load(std::memory_order_relaxed)) {
    denoiseClass(SemanticType::STEEP_SLOPE, 2);
  }
  if (any_dropoff.load(std::memory_order_relaxed)) {
    denoiseClass(SemanticType::DROP_OFF, 2);
  }
}

} // namespace semantics
} // namespace rog_terrain_perception
