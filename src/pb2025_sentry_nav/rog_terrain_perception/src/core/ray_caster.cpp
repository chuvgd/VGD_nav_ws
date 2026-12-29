#include "rog_terrain_perception/core/ray_caster.hpp"

#include <algorithm>
#include <cmath>

#ifdef ROG_TERRAIN_USE_TBB
#include <tbb/parallel_for.h>
#endif

namespace rog_terrain_perception {
namespace core {

namespace {

// Shared read-only Amanatides-Woo 3D DDA traversal supporting anisotropic
// (resolution_xy, resolution_z).  Invokes `onVoxel(cidx, local_zi, vidx)` for
// each candidate free voxel along the ray.
template <typename OnVoxel>
void traverseRayDDA(const VoxelBitboardMap &map, double sx, double sy,
                    double sz, double robot_z, double min_clearance,
                    const RayEndpoint &ep, uint8_t frame_tag,
                    bool check_miss_tag, OnVoxel &&onVoxel) {
  const int nx = map.nx_;
  const int ny = map.ny_;
  const int nz = map.nz_;
  if (nx <= 0 || ny <= 0 || nz <= 0) {
    return;
  }
  const int origin_gx = map.origin_gx_;
  const int origin_gy = map.origin_gy_;
  const int origin_gz = map.origin_gz_;
  const double res_xy = map.resolution_;
  const double inv_res_xy = map.inv_resolution_;
  const double res_z = map.resolution_z_;
  const double inv_res_z = map.inv_resolution_z_;
  const size_t ny_sz = static_cast<size_t>(ny);
  const size_t nz_sz = static_cast<size_t>(nz);

  const double dx = ep.ex - sx;
  const double dy = ep.ey - sy;
  const double dz = ep.ez - sz;
  const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
  if (dist < 0.25) {
    return;
  }

  double t_min = 0.25 / dist;
  const double stop_margin = std::max(res_xy, res_z) * 1.2;
  double t_max =
      ep.has_in_grid_hit ? std::max(0.0, (dist - stop_margin) / dist) : 1.0;
  if (t_min >= t_max) {
    return;
  }

  const double min_x = static_cast<double>(origin_gx) * res_xy;
  const double max_x = static_cast<double>(origin_gx + nx) * res_xy - 1e-6;
  const double min_y = static_cast<double>(origin_gy) * res_xy;
  const double max_y = static_cast<double>(origin_gy + ny) * res_xy - 1e-6;
  const double min_z = static_cast<double>(origin_gz) * res_z;
  const double max_z = static_cast<double>(origin_gz + nz) * res_z - 1e-6;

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

  int gx = std::clamp(static_cast<int>(std::floor(p0x * inv_res_xy)), origin_gx,
                      origin_gx + nx - 1);
  int gy = std::clamp(static_cast<int>(std::floor(p0y * inv_res_xy)), origin_gy,
                      origin_gy + ny - 1);
  int gz = std::clamp(static_cast<int>(std::floor(p0z * inv_res_z)), origin_gz,
                      origin_gz + nz - 1);

  const int gx_end = std::clamp(static_cast<int>(std::floor(p1x * inv_res_xy)),
                                origin_gx, origin_gx + nx - 1);
  const int gy_end = std::clamp(static_cast<int>(std::floor(p1y * inv_res_xy)),
                                origin_gy, origin_gy + ny - 1);
  const int gz_end = std::clamp(static_cast<int>(std::floor(p1z * inv_res_z)),
                                origin_gz, origin_gz + nz - 1);

  const uint8_t hit_tag = static_cast<uint8_t>(0x80u | frame_tag);
  if (!ep.has_in_grid_hit && check_miss_tag) {
    const size_t end_vidx =
        map.voxelIndex(map.colIndex(gx_end, gy_end), gz_end);
    const uint8_t lf = map.voxels_[end_vidx].last_frame;
    if (lf == frame_tag || lf == hit_tag) {
      return;
    }
  }

  const int step_x = (dx > 1e-9) ? 1 : (dx < -1e-9 ? -1 : 0);
  const int step_y = (dy > 1e-9) ? 1 : (dy < -1e-9 ? -1 : 0);
  const int step_z = (dz > 1e-9) ? 1 : (dz < -1e-9 ? -1 : 0);

  const double t_delta_x = (step_x != 0) ? (res_xy / std::abs(dx)) : 1e30;
  const double t_delta_y = (step_y != 0) ? (res_xy / std::abs(dy)) : 1e30;
  const double t_delta_z = (step_z != 0) ? (res_z / std::abs(dz)) : 1e30;

  double t_max_x = (step_x != 0)
                       ? (((step_x > 0 ? (gx + 1) : gx) * res_xy - sx) / dx)
                       : 1e30;
  double t_max_y = (step_y != 0)
                       ? (((step_y > 0 ? (gy + 1) : gy) * res_xy - sy) / dy)
                       : 1e30;
  double t_max_z =
      (step_z != 0) ? (((step_z > 0 ? (gz + 1) : gz) * res_z - sz) / dz) : 1e30;

  int wx = VoxelBitboardMap::wrapCoord(gx, nx);
  int wy = VoxelBitboardMap::wrapCoord(gy, ny);
  int wz = VoxelBitboardMap::wrapCoord(gz, nz);

  // Protect observed ground ONLY when the downward ray actually terminates on
  // or near the ground surface (not on an elevated wall/obstacle below sz).
  bool endpoint_is_ground = false;
  if (ep.has_in_grid_hit && dz < -1e-4) {
    if (ep.egx >= origin_gx && ep.egx < origin_gx + nx && ep.egy >= origin_gy &&
        ep.egy < origin_gy + ny) {
      const float end_gz = map.col_active_z_[map.colIndex(ep.egx, ep.egy)];
      if (std::isfinite(end_gz)) {
        endpoint_is_ground =
            (ep.ez <= static_cast<double>(end_gz) + min_clearance);
      } else {
        endpoint_is_ground = (ep.ez <= robot_z + 0.15);
      }
    } else {
      endpoint_is_ground = (ep.ez <= robot_z + 0.15);
    }
  }
  const double ground_guard_z = ep.ez + 0.08;
  const int max_steps = nx + ny + nz;
  const int l_min = map.lMin();

  for (int step = 0; step < max_steps; ++step) {
    if (ep.has_in_grid_hit && gx == ep.egx && gy == ep.egy && gz == ep.egz) {
      break;
    }

    const double voxel_z = (static_cast<double>(gz) + 0.5) * res_z;
    if (!(endpoint_is_ground && voxel_z < ground_guard_z)) {
      const size_t cidx =
          static_cast<size_t>(wx) * ny_sz + static_cast<size_t>(wy);
      const size_t vidx = cidx * nz_sz + static_cast<size_t>(wz);
      const VoxelCell &cell = map.voxels_[vidx];
      if (cell.last_frame != hit_tag &&
          static_cast<int>(cell.log_odds) > l_min) {
        onVoxel(cidx, gz - origin_gz, vidx);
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

} // namespace

void castRayDDA(VoxelBitboardMap &map, double sx, double sy, double sz,
                double robot_z, double min_clearance, const RayEndpoint &ep,
                uint8_t frame_tag) {
  traverseRayDDA(map, sx, sy, sz, robot_z, min_clearance, ep, frame_tag, true,
                 [&](size_t cidx, int local_zi, size_t vidx) {
                   map.applyMiss(cidx, local_zi, vidx, frame_tag);
                 });
}

void castRaysBatch(VoxelBitboardMap &map, double sx, double sy, double sz,
                   double robot_z, double min_clearance,
                   const std::vector<RayEndpoint> &endpoints, uint8_t frame_tag,
                   bool enable_parallel, RayCasterScratch *scratch) {
  if (endpoints.empty()) {
    return;
  }
#ifdef ROG_TERRAIN_USE_TBB
  if (enable_parallel && endpoints.size() >= 256) {
    RayCasterScratch local_scratch;
    RayCasterScratch &sc = scratch ? *scratch : local_scratch;
    constexpr size_t kChunkSize = 128;
    const size_t num_chunks =
        std::min<size_t>(64, (endpoints.size() + kChunkSize - 1) / kChunkSize);
    if (sc.chunk_misses.size() < num_chunks) {
      sc.chunk_misses.resize(num_chunks);
    }
    const size_t per_chunk = (endpoints.size() + num_chunks - 1) / num_chunks;

    tbb::parallel_for(
        tbb::blocked_range<size_t>(0, num_chunks, 1),
        [&](const tbb::blocked_range<size_t> &r) {
          for (size_t c = r.begin(); c != r.end(); ++c) {
            auto &local = sc.chunk_misses[c];
            local.clear();
            if (local.capacity() < 2048) {
              local.reserve(2048);
            }
            const size_t i_begin = c * per_chunk;
            const size_t i_end =
                std::min(endpoints.size(), i_begin + per_chunk);
            for (size_t i = i_begin; i < i_end; ++i) {
              traverseRayDDA(
                  map, sx, sy, sz, robot_z, min_clearance, endpoints[i],
                  frame_tag, false,
                  [&](size_t cidx, int local_zi, size_t /*vidx*/) {
                    local.push_back(static_cast<uint32_t>(
                        (cidx << 6) | static_cast<size_t>(local_zi & 63)));
                  });
            }
          }
        });

    const size_t nz_sz = static_cast<size_t>(map.nz_);
    const auto &wz_lut = map.wz_lut_;
    for (size_t c = 0; c < num_chunks; ++c) {
      for (PackedRayMiss packed : sc.chunk_misses[c]) {
        const size_t cidx = static_cast<size_t>(packed >> 6);
        const int local_zi = static_cast<int>(packed & 63u);
        const size_t vidx =
            cidx * nz_sz +
            static_cast<size_t>(wz_lut[static_cast<size_t>(local_zi)]);
        map.applyMiss(cidx, local_zi, vidx, frame_tag);
      }
    }
    return;
  }
#else
  (void)enable_parallel;
  (void)scratch;
#endif
  for (const auto &ep : endpoints) {
    castRayDDA(map, sx, sy, sz, robot_z, min_clearance, ep, frame_tag);
  }
}

} // namespace core
} // namespace rog_terrain_perception
