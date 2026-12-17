#include "rog_terrain_perception/core/ground_estimator.hpp"

#include <algorithm>
#include <cmath>

namespace rog_terrain_perception
{
namespace core
{

namespace {
inline int wrapCoord(int v, int n)
{
  const int r = v % n;
  return r < 0 ? r + n : r;
}
}  // namespace

void estimateGround(
  const GroundEstimationContext & ctx,
  std::vector<double> & ground_z,
  std::vector<double> & ground_z_smooth,
  std::vector<uint8_t> & ground_valid,
  std::vector<uint8_t> & ground_gap_dist,
  std::vector<int> & bfs_queue)
{
  if (!ctx.cols || !ctx.wz_lut || !ctx.z_world_lut || !ctx.log_odds ||
    !ctx.last_miss_time) {
    return;
  }
  const int nx = ctx.nx;
  const int ny = ctx.ny;
  const int nz = ctx.nz;
  const int origin_gx = ctx.origin_gx;
  const int origin_gy = ctx.origin_gy;
  const int origin_gz = ctx.origin_gz;
  const double resolution = ctx.resolution;
  const double inv_resolution = ctx.inv_resolution;
  const double robot_height = ctx.robot_height;
  const double step_height_thresh = ctx.step_height_thresh;
  const double r_x = ctx.robot_x;
  const double r_y = ctx.robot_y;
  const double r_z = ctx.robot_z;
  const size_t ny_sz = static_cast<size_t>(ny);
  const size_t nz_sz = static_cast<size_t>(nz);
  const auto & cols = *ctx.cols;
  const auto & wz_lut = *ctx.wz_lut;
  const auto & z_world_lut = *ctx.z_world_lut;
  const auto & log_odds = *ctx.log_odds;
  const auto & last_miss_time = *ctx.last_miss_time;
    // Stage 1.5: Robot-seeded connected ground reference ground_z(x, y)
    // via BFS flood-fill + smooth gap interpolation across occluded tunnel
    // floors (max 8 cells = 0.40m from each side).
    std::fill(ground_valid.begin(), ground_valid.end(), 0);
    std::fill(ground_gap_dist.begin(), ground_gap_dist.end(), 255);
    bfs_queue.clear();

    auto findLowestNearZ = [&](uint64_t mask, double ref_z, double max_dz,
                               double &out_z) -> bool {
      uint64_t m = mask;
      while (m != 0) {
        const int zi = __builtin_ctzll(m);
        m &= (m - 1);
        const double wz = z_world_lut[static_cast<size_t>(zi)];
        if (std::abs(wz - ref_z) <= max_dz) {
          out_z = wz;
          return true;
        }
      }
      return false;
    };

    const int rix = std::clamp(
        static_cast<int>(std::floor(r_x * inv_resolution)) - origin_gx, 0,
        nx - 1);
    const int riy = std::clamp(
        static_cast<int>(std::floor(r_y * inv_resolution)) - origin_gy, 0,
        ny - 1);

    constexpr int kSeedRadius = 13; // 0.65m around robot footprint
    for (int dx = -kSeedRadius; dx <= kSeedRadius; ++dx) {
      const int ix = rix + dx;
      if (ix < 0 || ix >= nx) {
        continue;
      }
      for (int dy = -kSeedRadius; dy <= kSeedRadius; ++dy) {
        if (dx * dx + dy * dy > kSeedRadius * kSeedRadius) {
          continue;
        }
        const int iy = riy + dy;
        if (iy < 0 || iy >= ny) {
          continue;
        }
        const size_t idx =
            static_cast<size_t>(ix) * ny_sz + static_cast<size_t>(iy);
        if (!cols[idx].valid) {
          continue;
        }
        double z_cand = 0.0;
        if (findLowestNearZ(cols[idx].occ_mask, r_z, 0.18, z_cand)) {
          ground_z[idx] = z_cand;
          ground_valid[idx] = 1;
          ground_gap_dist[idx] = 0;
          bfs_queue.push_back(static_cast<int>(idx));
        }
      }
    }
    const size_t r_idx =
        static_cast<size_t>(rix) * ny_sz + static_cast<size_t>(riy);
    if (!ground_valid[r_idx]) {
      ground_z[r_idx] = r_z;
      ground_valid[r_idx] = 1;
      ground_gap_dist[r_idx] = 0;
      bfs_queue.push_back(static_cast<int>(r_idx));
    }

    auto hasFreeSpaceBelow = [&](int nix, int niy, double z_lo_check,
                                 double z_hi_check, float col_hit_t) -> bool {
      const int gx_n = origin_gx + nix;
      const int gy_n = origin_gy + niy;
      const size_t base_idx =
          (static_cast<size_t>(wrapCoord(gx_n, nx)) * ny_sz +
           static_cast<size_t>(wrapCoord(gy_n, ny))) *
          nz_sz;
      const int zi_lo = std::max(
          0, static_cast<int>(std::floor(z_lo_check * inv_resolution)) -
                 origin_gz);
      const int zi_hi = std::min(
          nz - 1, static_cast<int>(std::floor(z_hi_check * inv_resolution)) -
                       origin_gz);
      const float min_miss_t = col_hit_t - 1.0f;
      for (int zi = zi_lo; zi <= zi_hi; ++zi) {
        const size_t vidx =
            base_idx + static_cast<size_t>(wz_lut[static_cast<size_t>(zi)]);
        if (log_odds[vidx] < 0 && last_miss_time[vidx] >= min_miss_t) {
          return true;
        }
      }
      return false;
    };

    // Phase A: BFS across real connected ground cells
    size_t q_head = 0;
    while (q_head < bfs_queue.size()) {
      const int cur = bfs_queue[q_head++];
      const int cx = cur / ny;
      const int cy = cur % ny;
      const double gz_cur = ground_z[static_cast<size_t>(cur)];

      for (int dx = -1; dx <= 1; ++dx) {
        const int nix = cx + dx;
        if (nix < 0 || nix >= nx) {
          continue;
        }
        const size_t nrow = static_cast<size_t>(nix) * ny_sz;
        for (int dy = -1; dy <= 1; ++dy) {
          if (dx == 0 && dy == 0) {
            continue;
          }
          const int niy = cy + dy;
          if (niy < 0 || niy >= ny) {
            continue;
          }
          const size_t nidx = nrow + static_cast<size_t>(niy);
          if (ground_valid[nidx] || !cols[nidx].valid) {
            continue;
          }
          double z_cand = 0.0;
          if (findLowestNearZ(cols[nidx].occ_mask, gz_cur, step_height_thresh,
                              z_cand)) {
            // Prevent BFS from climbing from a ramp crest onto a floating
            // tunnel beam that has raycast free space underneath it.
            if (z_cand >= gz_cur + 0.10 &&
                hasFreeSpaceBelow(nix, niy, gz_cur - 0.05, z_cand - resolution,
                                  cols[nidx].col_last_hit_time)) {
              continue;
            }
            ground_z[nidx] = z_cand;
            ground_valid[nidx] = 1;
            ground_gap_dist[nidx] = 0;
            bfs_queue.push_back(static_cast<int>(nidx));
          }
        }
      }
    }

    // Phase A2: Independent seeding for disconnected flat lower floors
    // (e.g., tunnel floor below a ramp when robot is on the ramp at higher
    // r_z), so Phase B interpolates lower-tunnel ground from the lower floor
    // rather than dragging upper-ramp r_z over the lower tunnel.
    const size_t a2_start = bfs_queue.size();
    for (int ix = 1; ix + 1 < nx; ++ix) {
      const size_t row_off = static_cast<size_t>(ix) * ny_sz;
      for (int iy = 1; iy + 1 < ny; ++iy) {
        const size_t idx = row_off + static_cast<size_t>(iy);
        if (ground_valid[idx] || !cols[idx].valid) {
          continue;
        }
        const double z0 = cols[idx].z_low;
        if (z0 < r_z - 0.70 || z0 > r_z - 0.12) {
          continue;
        }
        int flat_nbrs = 0;
        for (int dx = -1; dx <= 1; ++dx) {
          const size_t nrow = static_cast<size_t>(ix + dx) * ny_sz;
          for (int dy = -1; dy <= 1; ++dy) {
            if (dx == 0 && dy == 0) {
              continue;
            }
            const size_t nidx = nrow + static_cast<size_t>(iy + dy);
            if (cols[nidx].valid && std::abs(cols[nidx].z_low - z0) <= 0.04) {
              flat_nbrs++;
            }
          }
        }
        if (flat_nbrs >= 3 &&
            !hasFreeSpaceBelow(ix, iy, z0 - 0.35, z0 - resolution,
                               cols[idx].col_last_hit_time)) {
          ground_z[idx] = z0;
          ground_valid[idx] = 1;
          ground_gap_dist[idx] = 0;
          bfs_queue.push_back(static_cast<int>(idx));
        }
      }
    }
    q_head = a2_start;
    while (q_head < bfs_queue.size()) {
      const int cur = bfs_queue[q_head++];
      const int cx = cur / ny;
      const int cy = cur % ny;
      const double gz_cur = ground_z[static_cast<size_t>(cur)];
      for (int dx = -1; dx <= 1; ++dx) {
        const int nix = cx + dx;
        if (nix < 0 || nix >= nx) {
          continue;
        }
        const size_t nrow = static_cast<size_t>(nix) * ny_sz;
        for (int dy = -1; dy <= 1; ++dy) {
          if (dx == 0 && dy == 0) {
            continue;
          }
          const int niy = cy + dy;
          if (niy < 0 || niy >= ny) {
            continue;
          }
          const size_t nidx = nrow + static_cast<size_t>(niy);
          if (ground_valid[nidx] || !cols[nidx].valid) {
            continue;
          }
          double z_cand = 0.0;
          if (findLowestNearZ(cols[nidx].occ_mask, gz_cur, step_height_thresh,
                              z_cand)) {
            if (z_cand >= gz_cur + 0.10 &&
                hasFreeSpaceBelow(nix, niy, gz_cur - 0.05, z_cand - resolution,
                                  cols[nidx].col_last_hit_time)) {
              continue;
            }
            ground_z[nidx] = z_cand;
            ground_valid[nidx] = 1;
            ground_gap_dist[nidx] = 0;
            bfs_queue.push_back(static_cast<int>(nidx));
          }
        }
      }
    }

    // Phase B: Smooth gap interpolation across occluded tunnel floors / scan
    // gaps (up to 24 cells = 1.20m per side = 2.40m occluded span when column
    // is empty or overhead-only so ground_z carries continuously across the
    // 12x12m window under far tunnel entrances; 10 cells otherwise).
    constexpr uint8_t kMaxGapCellsNormal = 10;
    constexpr uint8_t kMaxGapCellsTunnel = 40;
    q_head = 0;
    while (q_head < bfs_queue.size()) {
      const int cur = bfs_queue[q_head++];
      const uint8_t cur_gap = ground_gap_dist[static_cast<size_t>(cur)];
      if (cur_gap >= kMaxGapCellsTunnel) {
        continue;
      }
      const int cx = cur / ny;
      const int cy = cur % ny;
      const double gz_cur = ground_z[static_cast<size_t>(cur)];

      for (int dx = -1; dx <= 1; ++dx) {
        const int nix = cx + dx;
        if (nix < 0 || nix >= nx) {
          continue;
        }
        const size_t nrow = static_cast<size_t>(nix) * ny_sz;
        for (int dy = -1; dy <= 1; ++dy) {
          if (dx == 0 && dy == 0) {
            continue;
          }
          const int niy = cy + dy;
          if (niy < 0 || niy >= ny) {
            continue;
          }
          const size_t nidx = nrow + static_cast<size_t>(niy);
          if (ground_valid[nidx]) {
            continue;
          }
          const bool unobstructed_tunnel_gap =
              (!cols[nidx].valid ||
               cols[nidx].z_low >= gz_cur + robot_height);
          const uint8_t max_gap =
              unobstructed_tunnel_gap ? kMaxGapCellsTunnel : kMaxGapCellsNormal;
          if (cur_gap >= max_gap) {
            continue;
          }
          double z_cand = 0.0;
          const bool valid_ground_reanchor =
              cols[nidx].valid &&
              findLowestNearZ(cols[nidx].occ_mask, gz_cur, 0.14, z_cand) &&
              !(z_cand >= gz_cur + 0.10 &&
                hasFreeSpaceBelow(nix, niy, gz_cur - 0.05, z_cand - resolution,
                                  cols[nidx].col_last_hit_time));
          if (valid_ground_reanchor) {
            ground_z[nidx] = z_cand;
            ground_valid[nidx] = 1;
            ground_gap_dist[nidx] = 0;
            bfs_queue.push_back(static_cast<int>(nidx));
          } else {
            // Smoothly average already-valid neighbor ground_z values
            double sum_gz = 0.0;
            int cnt_gz = 0;
            for (int gx_d = -1; gx_d <= 1; ++gx_d) {
              const int ax = nix + gx_d;
              if (ax < 0 || ax >= nx) {
                continue;
              }
              for (int gy_d = -1; gy_d <= 1; ++gy_d) {
                const int ay = niy + gy_d;
                if (ay < 0 || ay >= ny) {
                  continue;
                }
                const size_t aidx =
                    static_cast<size_t>(ax) * ny_sz + static_cast<size_t>(ay);
                if (ground_valid[aidx]) {
                  sum_gz += ground_z[aidx];
                  cnt_gz++;
                }
              }
            }
            ground_z[nidx] = (cnt_gz > 0) ? (sum_gz / cnt_gz) : gz_cur;
            ground_valid[nidx] = 1;
            ground_gap_dist[nidx] = static_cast<uint8_t>(cur_gap + 1);
            bfs_queue.push_back(static_cast<int>(nidx));
          }
        }
      }
    }

    // Stage 1.6: Edge-preserving 3x3 smoothing of ground_z -> ground_z_smooth
    // Removes 0.05m Z-voxel quantization staircases on ramps while preserving
    // sharp step/cliff discontinuities (|dz| <= step_height_thresh).
    for (int ix = 0; ix < nx; ++ix) {
      const size_t row_off = static_cast<size_t>(ix) * ny_sz;
      for (int iy = 0; iy < ny; ++iy) {
        const size_t idx = row_off + static_cast<size_t>(iy);
        if (!ground_valid[idx]) {
          ground_z_smooth[idx] = 0.0;
          continue;
        }
        const double gz0 = ground_z[idx];
        double sum_g = gz0;
        int cnt_g = 1;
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
            const size_t nidx = nrow + static_cast<size_t>(niy);
            if (ground_valid[nidx] &&
                std::abs(ground_z[nidx] - gz0) <= step_height_thresh) {
              sum_g += ground_z[nidx];
              cnt_g++;
            }
          }
        }
        ground_z_smooth[idx] = sum_g / static_cast<double>(cnt_g);
      }
    }

}

}  // namespace core
}  // namespace rog_terrain_perception
