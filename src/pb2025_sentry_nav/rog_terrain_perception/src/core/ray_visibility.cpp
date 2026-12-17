#include "rog_terrain_perception/core/ray_visibility.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace rog_terrain_perception {
namespace core {

namespace {
inline int wrapCoord(int v, int n) {
  const int r = v % n;
  return r < 0 ? r + n : r;
}
} // namespace

bool computeAngularBin(double dx, double dy, double dz, double dist,
                       int kAzBins, int kElBins, double kElMinDeg,
                       double kElStepDeg, int &az_bin, int &el_bin) {

  if (dist < 1e-4) {
    return false;
  }
  constexpr double kRadToDeg = 180.0 / M_PI;
  const double az_deg = std::atan2(dy, dx) * kRadToDeg + 180.0; // [0, 360)
  const double sin_el = std::clamp(dz / dist, -1.0, 1.0);
  const double el_deg = std::asin(sin_el) * kRadToDeg;
  az_bin = static_cast<int>(std::floor(az_deg)) % kAzBins;
  if (az_bin < 0) {
    az_bin += kAzBins;
  }
  el_bin = static_cast<int>(std::floor((el_deg - kElMinDeg) / kElStepDeg));
  return (el_bin >= 0 && el_bin < kElBins);
}

void castRayDDA(const RayVisibilityContext &ctx, const RayVisibilityConfig &cfg,
                double sx, double sy, double sz, double ex, double ey,
                double ez, int egx, int egy, int egz, bool has_endpoint_hit,
                float cur_time_rel) {
  if (!ctx.log_odds || !ctx.last_hit_frame || !ctx.last_miss_frame ||
      !ctx.last_miss_time || !ctx.col_occ_count) {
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
  const uint32_t frame_id = ctx.frame_id;
  auto &log_odds = *ctx.log_odds;
  auto &last_hit_frame = *ctx.last_hit_frame;
  auto &last_miss_frame = *ctx.last_miss_frame;
  auto &last_miss_time = *ctx.last_miss_time;
  auto &col_occ_count = *ctx.col_occ_count;
  auto colIndex = [&](int gx, int gy) -> size_t {
    const int wx = wrapCoord(gx, nx);
    const int wy = wrapCoord(gy, ny);
    return static_cast<size_t>(wx) * static_cast<size_t>(ny) +
           static_cast<size_t>(wy);
  };
  (void)egx;
  (void)egy;
  (void)egz;
  (void)has_endpoint_hit;
  (void)cur_time_rel;

  const double dx = ex - sx;
  const double dy = ey - sy;
  const double dz = ez - sz;
  const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
  if (dist < 0.25) {
    return;
  }

  double t_min = 0.25 / dist;
  double t_max =
      has_endpoint_hit ? std::max(0.0, (dist - resolution * 1.2) / dist) : 1.0;
  if (t_min >= t_max) {
    return;
  }

  const double min_x = static_cast<double>(origin_gx) * resolution;
  const double max_x = static_cast<double>(origin_gx + nx) * resolution - 1e-6;
  const double min_y = static_cast<double>(origin_gy) * resolution;
  const double max_y = static_cast<double>(origin_gy + ny) * resolution - 1e-6;
  const double min_z = static_cast<double>(origin_gz) * resolution;
  const double max_z = static_cast<double>(origin_gz + nz) * resolution - 1e-6;

  auto clipAxis = [&](double s, double d, double lo, double hi) -> bool {
    if (std::abs(d) < 1e-9) {
      return (s >= lo && s <= hi);
    }
    const double inv_d = 1.0 / d;
    double t0 = (lo - s) * inv_d;
    double t1 = (hi - s) * inv_d;
    if (t0 > t1) {
      std::swap(t0, t1);
    }
    if (t0 > t_min) {
      t_min = t0;
    }
    if (t1 < t_max) {
      t_max = t1;
    }
    return t_min < t_max;
  };

  if (!clipAxis(sx, dx, min_x, max_x) || !clipAxis(sy, dy, min_y, max_y) ||
      !clipAxis(sz, dz, min_z, max_z)) {
    return;
  }

  const double p0x = sx + dx * t_min;
  const double p0y = sy + dy * t_min;
  const double p0z = sz + dz * t_min;
  const double p1x = sx + dx * t_max;
  const double p1y = sy + dy * t_max;
  const double p1z = sz + dz * t_max;

  int gx = std::clamp(static_cast<int>(std::floor(p0x * inv_resolution)),
                      origin_gx, origin_gx + nx - 1);
  int gy = std::clamp(static_cast<int>(std::floor(p0y * inv_resolution)),
                      origin_gy, origin_gy + ny - 1);
  int gz = std::clamp(static_cast<int>(std::floor(p0z * inv_resolution)),
                      origin_gz, origin_gz + nz - 1);

  const int gx_end =
      std::clamp(static_cast<int>(std::floor(p1x * inv_resolution)), origin_gx,
                 origin_gx + nx - 1);
  const int gy_end =
      std::clamp(static_cast<int>(std::floor(p1y * inv_resolution)), origin_gy,
                 origin_gy + ny - 1);
  const int gz_end =
      std::clamp(static_cast<int>(std::floor(p1z * inv_resolution)), origin_gz,
                 origin_gz + nz - 1);

  if (!has_endpoint_hit) {
    const size_t end_vidx = colIndex(gx_end, gy_end) * static_cast<size_t>(nz) +
                            static_cast<size_t>(wrapCoord(gz_end, nz));
    if (last_miss_frame[end_vidx] == ctx.frame_id ||
        last_hit_frame[end_vidx] == ctx.frame_id) {
      return;
    }
  }

  const int step_x = (dx > 1e-9) ? 1 : (dx < -1e-9 ? -1 : 0);
  const int step_y = (dy > 1e-9) ? 1 : (dy < -1e-9 ? -1 : 0);
  const int step_z = (dz > 1e-9) ? 1 : (dz < -1e-9 ? -1 : 0);

  const double t_delta_x = (step_x != 0) ? (resolution / std::abs(dx)) : 1e30;
  const double t_delta_y = (step_y != 0) ? (resolution / std::abs(dy)) : 1e30;
  const double t_delta_z = (step_z != 0) ? (resolution / std::abs(dz)) : 1e30;

  double t_max_x = (step_x != 0)
                       ? (((step_x > 0 ? (gx + 1) : gx) * resolution - sx) / dx)
                       : 1e30;
  double t_max_y = (step_y != 0)
                       ? (((step_y > 0 ? (gy + 1) : gy) * resolution - sy) / dy)
                       : 1e30;
  double t_max_z = (step_z != 0)
                       ? (((step_z > 0 ? (gz + 1) : gz) * resolution - sz) / dz)
                       : 1e30;

  int wx = wrapCoord(gx, nx);
  int wy = wrapCoord(gy, ny);
  int wz = wrapCoord(gz, nz);

  const int max_steps = nx + ny + nz;
  const size_t ny_sz = static_cast<size_t>(ny);
  const size_t nz_sz = static_cast<size_t>(nz);
  const bool downward_ray = (has_endpoint_hit && dz < -1e-4);
  const double ground_guard_z = ez + 0.08;

  for (int step = 0; step < max_steps; ++step) {
    if (has_endpoint_hit && gx == egx && gy == egy && gz == egz) {
      break;
    }

    // Protect observed ground voxels from grazing downward rays
    const double voxel_z = (static_cast<double>(gz) + 0.5) * resolution;
    const bool skip_grazing_ground = (downward_ray && voxel_z < ground_guard_z);

    if (!skip_grazing_ground) {
      const size_t cidx =
          static_cast<size_t>(wx) * ny_sz + static_cast<size_t>(wy);
      const size_t vidx = cidx * nz_sz + static_cast<size_t>(wz);
      if (last_hit_frame[vidx] != ctx.frame_id &&
          last_miss_frame[vidx] != ctx.frame_id) {
        last_miss_frame[vidx] = ctx.frame_id;
        last_miss_time[vidx] = cur_time_rel;
        const int16_t prev = log_odds[vidx];
        if (prev > cfg.l_min) {
          const int16_t next = static_cast<int16_t>(std::max<int>(
              cfg.l_min, static_cast<int>(prev) - cfg.l_miss_ray));
          log_odds[vidx] = next;
          if (prev >= cfg.l_occ_thresh && next < cfg.l_occ_thresh &&
              col_occ_count[cidx] > 0) {
            col_occ_count[cidx]--;
          }
        }
      }
    }

    if (gx == gx_end && gy == gy_end && gz == gz_end) {
      break;
    }

    if (t_max_x <= t_max_y && t_max_x <= t_max_z) {
      gx += step_x;
      if (gx < origin_gx || gx >= origin_gx + nx) {
        break;
      }
      wx += step_x;
      if (wx >= nx) {
        wx = 0;
      } else if (wx < 0) {
        wx = nx - 1;
      }
      t_max_x += t_delta_x;
    } else if (t_max_y <= t_max_z) {
      gy += step_y;
      if (gy < origin_gy || gy >= origin_gy + ny) {
        break;
      }
      wy += step_y;
      if (wy >= ny) {
        wy = 0;
      } else if (wy < 0) {
        wy = ny - 1;
      }
      t_max_y += t_delta_y;
    } else {
      gz += step_z;
      if (gz < origin_gz || gz >= origin_gz + nz) {
        break;
      }
      wz += step_z;
      if (wz >= nz) {
        wz = 0;
      } else if (wz < 0) {
        wz = nz - 1;
      }
      t_max_z += t_delta_z;
    }
  }
}

void clearDynamicObstaclesAngular(const RayVisibilityContext &ctx,
                                  const RayVisibilityConfig &cfg, double sx,
                                  double sy, double sz, double r_z,
                                  float cur_time_rel) {
  if (!ctx.log_odds || !ctx.last_hit_frame || !ctx.last_hit_time ||
      !ctx.last_miss_time || !ctx.col_occ_count || !ctx.wz_lut ||
      !ctx.z_world_lut || !ctx.bin_max_range) {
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
  const uint32_t frame_id = ctx.frame_id;
  auto &log_odds = *ctx.log_odds;
  auto &last_hit_frame = *ctx.last_hit_frame;
  auto &last_hit_time = *ctx.last_hit_time;
  auto &last_miss_time = *ctx.last_miss_time;
  auto &col_occ_count = *ctx.col_occ_count;
  auto &wz_lut = *ctx.wz_lut;
  auto &z_world_lut = *ctx.z_world_lut;
  auto &bin_max_range = *ctx.bin_max_range;
  constexpr int kAzBins = 360;
  constexpr int kElBins = 45;
  constexpr double kElMinDeg = -30.0;
  constexpr double kElStepDeg = 2.0;
  (void)inv_resolution;

  const double max_r_sq = cfg.angular_clear_range * cfg.angular_clear_range;
  const float margin = static_cast<float>(cfg.angular_clear_margin);
  const float min_age = static_cast<float>(cfg.angular_clear_min_age);
  const size_t ny_sz = static_cast<size_t>(ny);
  const size_t nz_sz = static_cast<size_t>(nz);

  for (int i = 0; i < nz; ++i) {
    const int gz = origin_gz + i;
    wz_lut[static_cast<size_t>(i)] = wrapCoord(gz, nz);
    z_world_lut[static_cast<size_t>(i)] =
        (static_cast<double>(gz) + 0.5) * resolution;
  }

  for (int ix = 0; ix < nx; ++ix) {
    const int gx = origin_gx + ix;
    const double wx = (static_cast<double>(gx) + 0.5) * resolution;
    const double dx = wx - sx;
    if (dx * dx >= max_r_sq) {
      continue;
    }
    const int wx_idx = wrapCoord(gx, nx);

    for (int iy = 0; iy < ny; ++iy) {
      const int gy = origin_gy + iy;
      const double wy = (static_cast<double>(gy) + 0.5) * resolution;
      const double dy = wy - sy;
      const double dxy_sq = dx * dx + dy * dy;
      if (dxy_sq >= max_r_sq || dxy_sq < 0.09) {
        continue;
      }

      const int wy_idx = wrapCoord(gy, ny);
      const size_t cidx =
          static_cast<size_t>(wx_idx) * ny_sz + static_cast<size_t>(wy_idx);
      if (col_occ_count[cidx] == 0) {
        continue;
      }

      const size_t base_idx = cidx * nz_sz;
      double col_min_z = std::numeric_limits<double>::max();
      for (int zi = 0; zi < nz; ++zi) {
        const size_t vidx =
            base_idx + static_cast<size_t>(wz_lut[static_cast<size_t>(zi)]);
        if (log_odds[vidx] >= cfg.l_occ_thresh) {
          col_min_z = z_world_lut[static_cast<size_t>(zi)];
          break;
        }
      }
      if (col_min_z > 1e8) {
        continue;
      }
      // Floor reference for this column: protect ground voxels, clear elevated
      // body voxels even when a dynamic box's front face had no floor hit.
      const double z_floor_est = (col_min_z > r_z + 0.15) ? r_z : col_min_z;
      const double clear_min_z = z_floor_est + cfg.min_clearance;

      for (int zi = 0; zi < nz; ++zi) {
        const double wz = z_world_lut[static_cast<size_t>(zi)];
        if (wz <= clear_min_z) {
          continue;
        }
        const size_t vidx =
            base_idx + static_cast<size_t>(wz_lut[static_cast<size_t>(zi)]);
        if (log_odds[vidx] < cfg.l_occ_thresh) {
          continue;
        }
        if (last_hit_frame[vidx] == ctx.frame_id) {
          continue;
        }
        const float age = cur_time_rel - last_hit_time[vidx];
        if (age < min_age) {
          continue;
        }

        const double dz = wz - sz;
        const double vrange = std::sqrt(dxy_sq + dz * dz);
        int az_bin = 0, el_bin = 0;
        if (!computeAngularBin(dx, dy, dz, vrange, kAzBins, kElBins, kElMinDeg,
                               kElStepDeg, az_bin, el_bin)) {
          continue;
        }
        const float bin_r =
            bin_max_range[static_cast<size_t>(el_bin * kAzBins + az_bin)];
        if (bin_r > static_cast<float>(vrange) + margin) {
          last_miss_time[vidx] = cur_time_rel;
          const int16_t prev = log_odds[vidx];
          const int16_t next = static_cast<int16_t>(
              std::max<int>(cfg.l_min, static_cast<int>(prev) - cfg.l_miss));
          log_odds[vidx] = next;
          if (prev >= cfg.l_occ_thresh && next < cfg.l_occ_thresh &&
              col_occ_count[cidx] > 0) {
            col_occ_count[cidx]--;
          }
        }
      }
    }
  }
}

} // namespace core
} // namespace rog_terrain_perception
