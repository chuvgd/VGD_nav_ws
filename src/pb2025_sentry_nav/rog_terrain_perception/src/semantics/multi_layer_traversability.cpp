#include "rog_terrain_perception/semantics/multi_layer_traversability.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <limits>

#ifdef ROG_TERRAIN_USE_TBB
#include <tbb/parallel_for.h>
#endif

#include "rog_terrain_perception/semantics/column_features.hpp"

namespace rog_terrain_perception {
namespace semantics {

namespace {

constexpr int kVirtualGapLayer = kMaxColumnLayers; // 4

// Bit-pack (ix, iy, layer) directly into uint32_t (14b ix | 14b iy | 3b layer)
// so BFS pops never execute integer division or modulo.
inline uint32_t packState(int ix, int iy, int layer) {
  return (static_cast<uint32_t>(ix) << 17) | (static_cast<uint32_t>(iy) << 3) |
         static_cast<uint32_t>(layer & 7);
}

inline int unpackIx(uint32_t state) { return static_cast<int>(state >> 17); }

inline int unpackIy(uint32_t state) {
  return static_cast<int>((state >> 3) & 0x3FFFu);
}

inline int unpackLayer(uint32_t state) { return static_cast<int>(state & 7u); }

inline int packCellXY(int ix, int iy) { return (ix << 15) | iy; }
inline int unpackCellX(int p) { return p >> 15; }
inline int unpackCellY(int p) { return p & 0x7FFF; }

// Find the passable real layer in `cl` whose top surface is closest to `ref_z`
// within +/- max_dz.  Rejects climbing upward onto a vertically thick solid
// wall/curb column (`z_top - z_bot >= min_clear` when `z_top > ref_z + res_z`)
// so BFS cannot "Spider-Man" climb up a vertical tunnel wall onto its roof.
inline bool findClosestPassableLayer(const ColumnLayers &cl, float ref_z,
                                     float max_dz, float min_clear, float res_z,
                                     int &out_k) {
  int best_k = -1;
  float best_diff = std::numeric_limits<float>::infinity();
  for (int k = 0; k < static_cast<int>(cl.count); ++k) {
    const auto &L = cl.layers[static_cast<size_t>(k)];
    if (!L.passable_headroom) {
      continue;
    }
    const float diff = std::abs(L.z_top - ref_z);
    if (diff > max_dz) {
      continue;
    }
    // Reject upward climb onto a solid vertical wall face (>= min_clear thick).
    if (L.z_top > ref_z + res_z + 1e-4f &&
        (L.z_top - L.z_bot) >= min_clear - 1e-4f &&
        L.z_bot <= ref_z + res_z + 1e-4f) {
      continue;
    }
    if (diff + 1e-5f < best_diff) {
      best_diff = diff;
      best_k = k;
    }
  }
  if (best_k >= 0) {
    out_k = best_k;
    return true;
  }
  return false;
}

// Returns true if ANY solid run in `cl` intrudes into the robot's vertical
// clearance envelope above floor height `gz`:
//   - run extends above `gz + min_clearance`, AND
//   - empty vertical clearance below run (`z_bot - gz`) < `robot_height`.
// If intrusive, writes the offending height into `out_body_z`.
inline bool findIntrusiveRun(const ColumnLayers &cl, float gz,
                             float min_clearance, float robot_height,
                             float &out_body_z) {
  for (int k = 0; k < static_cast<int>(cl.count); ++k) {
    const auto &L = cl.layers[static_cast<size_t>(k)];
    if (L.z_top < gz + min_clearance - 1e-4f) {
      continue;
    }
    const float clearance_below = L.z_bot - gz;
    if (clearance_below < robot_height - 1e-4f) {
      out_body_z = std::clamp(gz + min_clearance, L.z_bot, L.z_top);
      return true;
    }
  }
  return false;
}

// Check if there is a contiguous raycast-confirmed free-space gap of at least
// `required_cells` immediately underneath voxel index `lo_zi`.
inline bool hasFreeGapBelow(uint64_t free_bits, uint64_t occ_closed, int lo_zi,
                            int required_cells) {
  if (lo_zi <= 0 || required_cells <= 0) {
    return false;
  }
  int free_run = 0;
  for (int zi = lo_zi - 1; zi >= 0; --zi) {
    const uint64_t bit = uint64_t{1} << zi;
    if ((occ_closed & bit) != 0 || (free_bits & bit) == 0) {
      break;
    }
    if (++free_run >= required_cells) {
      return true;
    }
  }
  return false;
}

} // namespace

void extractColumnLayers(const core::VoxelBitboardMap &map,
                         const TerrainConfig &cfg,
                         std::vector<ColumnLayers> &col_layers,
                         std::vector<uint8_t> *col_layer_count) {
  const int nx = map.nx_;
  const int ny = map.ny_;
  const int nz = map.nz_;
  const size_t ny_sz = static_cast<size_t>(ny);
  const size_t total = static_cast<size_t>(nx) * ny_sz;
  col_layers.resize(total);
  if (col_layer_count) {
    col_layer_count->resize(total);
  }
  uint8_t *cnt_ptr = col_layer_count ? col_layer_count->data() : nullptr;

  const int gap_cells = std::max(
      0,
      static_cast<int>(std::lround(cfg.column_gap_fill / map.resolution_z_)));
  const float res_z = static_cast<float>(map.resolution_z_);
  const float robot_h =
      static_cast<float>(cfg.robot_height + cfg.clearance_margin);
  const auto &z_lut = map.z_world_lut_;
  const float nan_f = std::numeric_limits<float>::quiet_NaN();

  auto processRows = [&](int x_begin, int x_end) {
    for (int ix = x_begin; ix < x_end; ++ix) {
      const int wx = core::VoxelBitboardMap::wrapCoord(map.origin_gx_ + ix, nx);
      const size_t row_off = static_cast<size_t>(ix) * ny_sz;
      const size_t ring_row = static_cast<size_t>(wx) * ny_sz;
      for (int iy = 0; iy < ny; ++iy) {
        const int wy =
            core::VoxelBitboardMap::wrapCoord(map.origin_gy_ + iy, ny);
        const size_t cidx = ring_row + static_cast<size_t>(wy);
        const size_t idx = row_off + static_cast<size_t>(iy);

        ColumnLayers &cl = col_layers[idx];
        const uint64_t occ_raw = map.col_occ_bits_[cidx];
        cl.free_bits = map.col_free_bits_[cidx];
        if (occ_raw == 0) {
          cl.count = 0;
          cl.occ_closed = 0;
          if (cnt_ptr) {
            cnt_ptr[idx] = 0;
          }
          continue;
        }

        const uint64_t occ = closeVerticalMask(occ_raw, nz, gap_cells);
        cl.occ_closed = occ;

        const auto bounds = [&](int zi) {
          return map.hit_bounds_[cidx * nz + map.wz_lut_[zi]];
        };
        uint64_t m = occ;
        uint8_t n = 0;
        while (m != 0 && n < kMaxColumnLayers) {
          const int lo = __builtin_ctzll(m);
          const uint64_t shifted = m >> lo;
          const int run_len =
              (shifted == ~uint64_t{0}) ? (nz - lo) : __builtin_ctzll(~shifted);
          const int hi = std::min(nz - 1, lo + run_len - 1);
          VerticalLayer &L = cl.layers[n++];
          L.lo_zi = static_cast<uint8_t>(lo);
          L.hi_zi = static_cast<uint8_t>(hi);
          L.z_bot = static_cast<float>(z_lut[static_cast<size_t>(lo)]);
          L.z_top = static_cast<float>(z_lut[static_cast<size_t>(hi)]);
          // Use the same observed faces for virtual and measured floors.
          if (bounds(lo) != 0xf0)
            L.z_bot += ((bounds(lo) >> 4) - 8) * (res_z / 16.0f);
          if (bounds(hi) != 0xf0)
            L.z_top += ((bounds(hi) & 15) - 7) * (res_z / 16.0f);
          if (hi + 1 >= 64) {
            m = 0;
          } else {
            const uint64_t run_mask = ((uint64_t{1} << (hi - lo + 1)) - 1)
                                      << lo;
            m &= ~run_mask;
          }
        }
        cl.count = n;
        if (cnt_ptr) {
          cnt_ptr[idx] = n;
        }

        for (uint8_t k = 0; k < n; ++k) {
          VerticalLayer &L = cl.layers[k];
          if (k + 1 < n) {
            const VerticalLayer &above = cl.layers[k + 1];
            // The floor and beam can be closer than one voxel to the
            // clearance threshold. Bound their observed faces separately.

            const int floor_bin =
                bounds(L.hi_zi) == 0xf0 ? 15 : bounds(L.hi_zi) & 15;
            const int beam_bin =
                bounds(above.lo_zi) == 0xf0 ? 0 : bounds(above.lo_zi) >> 4;
            const int free_bins =
                16 * (above.lo_zi - L.hi_zi) + beam_bin - floor_bin - 1;
            L.headroom = free_bins * (res_z / 16.0f);
            L.has_ceiling = true;
            L.ceiling_z = above.z_bot;
            L.passable_headroom = (L.headroom + 1e-4f >= robot_h);
          } else {
            L.headroom =
                static_cast<float>(nz - 1 - static_cast<int>(L.hi_zi)) * res_z +
                1.0f;
            L.has_ceiling = false;
            L.ceiling_z = nan_f;
            L.passable_headroom = true;
          }
        }
      }
    }
  };

#ifdef ROG_TERRAIN_USE_TBB
  if (cfg.enable_parallel && nx >= 64) {
    tbb::parallel_for(tbb::blocked_range<int>(0, nx, 16),
                      [&](const tbb::blocked_range<int> &r) {
                        processRows(r.begin(), r.end());
                      });
  } else
#endif
  {
    processRows(0, nx);
  }
}

void solveMultiLayerTraversability(core::VoxelBitboardMap &map,
                                   const TerrainConfig &cfg, double r_x,
                                   double r_y, double r_z,
                                   MultiLayerScratch &scratch,
                                   std::vector<ActiveColumn> &active_cols) {
  const int nx = map.nx_;
  const int ny = map.ny_;
  const size_t ny_sz = static_cast<size_t>(ny);
  const size_t total = static_cast<size_t>(nx) * ny_sz;
  const double inv_res_xy = map.inv_resolution_;
  const float res_z = static_cast<float>(map.resolution_z_);
  const float min_clear = static_cast<float>(cfg.min_clearance);
  const float robot_h =
      static_cast<float>(cfg.robot_height + cfg.clearance_margin);
  const float step_h = static_cast<float>(cfg.step_height_thresh);
  const float rz_f = static_cast<float>(r_z);

  // Fast zero-fill of compact 24-byte ActiveColumn array + BFS scratch.
  active_cols.assign(total, ActiveColumn{});
  scratch.visited_layer_mask.resize(total);
  std::memset(scratch.visited_layer_mask.data(), 0, total);
  scratch.gap_dist.resize(total);
  std::memset(scratch.gap_dist.data(), 255, total);
  scratch.ref_ground_z.resize(total);
  scratch.ref_ground_valid.resize(total);
  std::memset(scratch.ref_ground_valid.data(), 0, total);

  scratch.real_queue.clear();
  scratch.gap_queue.clear();
  scratch.ref_queue.clear();
  if (scratch.real_queue.capacity() < total / 2) {
    scratch.real_queue.reserve(total / 2);
  }
  if (scratch.gap_queue.capacity() < total / 2) {
    scratch.gap_queue.reserve(total / 2);
  }
  if (scratch.ref_queue.capacity() < total / 4) {
    scratch.ref_queue.reserve(total / 4);
  }

  const auto &col_layers = scratch.col_layers;
  if (scratch.col_layer_count.size() != total) {
    scratch.col_layer_count.resize(total);
    for (size_t i = 0; i < total; ++i) {
      scratch.col_layer_count[i] = col_layers[i].count;
    }
  }
  const uint8_t *col_cnt = scratch.col_layer_count.data();

  // 1. Seed 3D multi-layer BFS from passable floor layers around the robot.
  const int rix = std::clamp(static_cast<int>(std::floor(r_x * inv_res_xy)) -
                                 map.origin_gx_,
                             0, nx - 1);
  const int riy = std::clamp(static_cast<int>(std::floor(r_y * inv_res_xy)) -
                                 map.origin_gy_,
                             0, ny - 1);
  const double seed_radius_m = std::max(0.65, cfg.self_filter_radius + 0.20);
  const int seed_r =
      std::max(3, static_cast<int>(std::ceil(seed_radius_m * inv_res_xy)));

  for (int dx = -seed_r; dx <= seed_r; ++dx) {
    const int ix = rix + dx;
    if (ix < 0 || ix >= nx) {
      continue;
    }
    const size_t row_off = static_cast<size_t>(ix) * ny_sz;
    for (int dy = -seed_r; dy <= seed_r; ++dy) {
      if (dx * dx + dy * dy > seed_r * seed_r) {
        continue;
      }
      const int iy = riy + dy;
      if (iy < 0 || iy >= ny) {
        continue;
      }
      const size_t u = row_off + static_cast<size_t>(iy);
      const auto &cl = col_layers[u];
      int k = -1;
      if (cl.count > 0 &&
          findClosestPassableLayer(cl, rz_f, step_h, min_clear, res_z, k)) {
        const auto &L = cl.layers[static_cast<size_t>(k)];
        scratch.visited_layer_mask[u] |= static_cast<uint8_t>(1u << k);
        scratch.gap_dist[u] = 0;
        ActiveColumn &ac = active_cols[u];
        ac.valid = 1;
        ac.reached = 1;
        ac.from_real_layer = 1;
        ac.has_surface = 1;
        ac.surface_z = L.z_top;
        ac.has_overhead = L.has_ceiling ? 1 : 0;
        ac.overhead_z = L.ceiling_z;
        scratch.real_queue.push_back(packState(ix, iy, k));
      }
    }
  }

  // Ensure robot footprint center always seeds even if floor under chassis was
  // occluded / self-filtered.
  const size_t r_u =
      static_cast<size_t>(rix) * ny_sz + static_cast<size_t>(riy);
  if (!active_cols[r_u].reached) {
    scratch.visited_layer_mask[r_u] |=
        static_cast<uint8_t>(1u << kVirtualGapLayer);
    scratch.gap_dist[r_u] = 0;
    ActiveColumn &ac = active_cols[r_u];
    ac.reached = 1;
    ac.from_real_layer = 0;
    ac.has_surface = 0;
    ac.surface_z = rz_f;
    scratch.gap_queue.push_back(packState(rix, riy, kVirtualGapLayer));
  }

  // 2. Flat 2-queue 3D 0-1 BFS over (ix, iy, layer_k) with zero-division
  //    bit-packed states and smart empty-void vs tunnel-ceiling gap bounds.
  //    Also seeds `ref_queue` directly on unreached occupied wall frontiers,
  //    eliminating the full-grid Step-3 frontier scan.
  const uint8_t max_gap_normal = static_cast<uint8_t>(std::clamp(
      static_cast<int>(std::round(cfg.normal_gap_max_dist * inv_res_xy)), 4,
      250));
  const uint8_t max_gap_tunnel = static_cast<uint8_t>(std::clamp(
      static_cast<int>(std::round(cfg.tunnel_gap_max_dist * inv_res_xy)), 8,
      250));
  const int self_r_cells =
      static_cast<int>(std::ceil(cfg.self_filter_radius * inv_res_xy));
  const uint8_t max_gap_self = static_cast<uint8_t>(
      std::clamp(std::max<int>(max_gap_normal, self_r_cells + 4), 4, 250));

  auto seedRefFrontier = [&](size_t nu, int nix, int niy, float gz) {
    if (scratch.ref_ground_valid[nu] == 0) {
      scratch.ref_ground_valid[nu] = 1;
      scratch.ref_ground_z[nu] = gz;
      scratch.ref_queue.push_back(packCellXY(nix, niy));
    }
  };

  size_t real_head = 0;
  size_t gap_head = 0;
  while (real_head < scratch.real_queue.size() ||
         gap_head < scratch.gap_queue.size()) {
    const uint32_t state = (real_head < scratch.real_queue.size())
                               ? scratch.real_queue[real_head++]
                               : scratch.gap_queue[gap_head++];
    const int cx = unpackIx(state);
    const int cy = unpackIy(state);
    const int cur_layer = unpackLayer(state);
    const size_t cur_u =
        static_cast<size_t>(cx) * ny_sz + static_cast<size_t>(cy);

    const bool cur_is_real = (cur_layer < kMaxColumnLayers);
    const float gz_cur =
        cur_is_real
            ? col_layers[cur_u].layers[static_cast<size_t>(cur_layer)].z_top
            : active_cols[cur_u].surface_z;
    const uint8_t cur_gap = cur_is_real ? uint8_t{0} : scratch.gap_dist[cur_u];
    const float dz_limit = step_h;
    const bool cur_under_overhead = (active_cols[cur_u].has_overhead != 0);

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
        const size_t nu = nrow + static_cast<size_t>(niy);
        const uint8_t n_cnt = col_cnt[nu];

        // Fast path for empty columns (no floor, no ceiling): stays 100%
        // L2-resident and NEVER touches the 128-byte ColumnLayers struct.
        if (n_cnt == 0) {
          if (scratch.visited_layer_mask[nu] != 0) {
            continue;
          }
          uint8_t max_gap = max_gap_normal;
          if (cur_under_overhead) {
            max_gap = max_gap_tunnel;
          } else if (std::abs(nix - rix) <= self_r_cells + 2 &&
                     std::abs(niy - riy) <= self_r_cells + 2) {
            max_gap = max_gap_self;
          }
          if (cur_gap >= max_gap) {
            continue;
          }
          scratch.visited_layer_mask[nu] =
              static_cast<uint8_t>(1u << kVirtualGapLayer);
          scratch.gap_dist[nu] = static_cast<uint8_t>(cur_gap + 1);
          ActiveColumn &nac = active_cols[nu];
          nac.reached = 1;
          nac.surface_z = gz_cur;
          scratch.gap_queue.push_back(packState(nix, niy, kVirtualGapLayer));
          continue;
        }

        const auto &cl_n = col_layers[nu];

        // Try stepping onto a real passable vertical layer first.
        int nk = -1;
        if (findClosestPassableLayer(cl_n, gz_cur, dz_limit, min_clear, res_z,
                                     nk)) {
          const uint8_t bit = static_cast<uint8_t>(1u << nk);
          if ((scratch.visited_layer_mask[nu] & bit) == 0) {
            scratch.visited_layer_mask[nu] |= bit;
            const auto &L = cl_n.layers[static_cast<size_t>(nk)];
            ActiveColumn &nac = active_cols[nu];
            // Never let a higher deck/roof layer overwrite an already-reached
            // lower tunnel floor!  Only upgrade a virtual-gap cell to a real
            // surface when the real layer is within `step_h` of its floor.
            if (!nac.reached || (!nac.from_real_layer && cur_gap == 0 &&
                                 std::abs(L.z_top - nac.surface_z) <= step_h)) {
              nac.valid = 1;
              nac.reached = 1;
              nac.from_real_layer = 1;
              nac.has_surface = 1;
              nac.surface_z = L.z_top;
              nac.has_overhead = L.has_ceiling ? 1 : 0;
              nac.overhead_z = L.ceiling_z;
              scratch.gap_dist[nu] = 0;
            }
            scratch.real_queue.push_back(packState(nix, niy, nk));
          }
          continue;
        }

        // Otherwise, allow virtual floor continuation under an overhead
        // ceiling ONLY if nothing intrudes into the robot clearance band.
        if (active_cols[nu].reached ||
            (scratch.visited_layer_mask[nu] &
             static_cast<uint8_t>(1u << kVirtualGapLayer)) != 0) {
          continue;
        }

        float dummy_body_z = 0.0f;
        if (findIntrusiveRun(cl_n, gz_cur, min_clear, robot_h, dummy_body_z)) {
          seedRefFrontier(nu, nix, niy, gz_cur);
          continue;
        }
        const uint8_t max_gap =
            ((cl_n.layers[0].z_bot - gz_cur) >= robot_h - 1e-4f)
                ? max_gap_tunnel
                : max_gap_normal;
        if (cur_gap >= max_gap) {
          seedRefFrontier(nu, nix, niy, gz_cur);
          continue;
        }

        // Smooth 8-neighbor floor interpolation under the overhead ceiling.
        float interp_z = gz_cur;
        {
          double sum_z = 0.0;
          int cnt_z = 0;
          for (int ax = -1; ax <= 1; ++ax) {
            const int rx = nix + ax;
            if (rx < 0 || rx >= nx) {
              continue;
            }
            const size_t arow = static_cast<size_t>(rx) * ny_sz;
            for (int ay = -1; ay <= 1; ++ay) {
              const int ry = niy + ay;
              if (ry < 0 || ry >= ny) {
                continue;
              }
              const ActiveColumn &aac =
                  active_cols[arow + static_cast<size_t>(ry)];
              if (aac.reached) {
                sum_z += static_cast<double>(aac.surface_z);
                ++cnt_z;
              }
            }
          }
          if (cnt_z > 0) {
            interp_z = static_cast<float>(sum_z / cnt_z);
          }
        }

        scratch.visited_layer_mask[nu] |=
            static_cast<uint8_t>(1u << kVirtualGapLayer);
        scratch.gap_dist[nu] = static_cast<uint8_t>(cur_gap + 1);
        ActiveColumn &nac = active_cols[nu];
        nac.reached = 1;
        nac.from_real_layer = 0;
        nac.has_surface = 0;
        nac.surface_z = interp_z;
        for (int k = 0; k < static_cast<int>(n_cnt); ++k) {
          const auto &L = cl_n.layers[static_cast<size_t>(k)];
          if ((L.z_bot - interp_z) >= robot_h - 1e-4f) {
            nac.valid = 1;
            nac.has_overhead = 1;
            nac.overhead_z = L.z_bot;
            break;
          }
        }
        scratch.gap_queue.push_back(packState(nix, niy, kVirtualGapLayer));
      }
    }
  }

  // 3. Propagate nearest reachable ground height into thick unreached OCCUPIED
  //    walls/pillars up to 0.75 m deep starting from the Step-2 frontier seeds.
  const int max_ref_steps =
      std::max(2, static_cast<int>(std::ceil(0.75 * inv_res_xy)) - 1);
  size_t rq_head = 0;
  for (int step = 0; step < max_ref_steps && rq_head < scratch.ref_queue.size();
       ++step) {
    const size_t level_end = scratch.ref_queue.size();
    while (rq_head < level_end) {
      const int cur = scratch.ref_queue[rq_head++];
      const int cx = unpackCellX(cur);
      const int cy = unpackCellY(cur);
      const size_t cur_u =
          static_cast<size_t>(cx) * ny_sz + static_cast<size_t>(cy);
      const float gz = scratch.ref_ground_z[cur_u];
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
          const size_t nu = nrow + static_cast<size_t>(niy);
          if (scratch.ref_ground_valid[nu] != 0 || col_cnt[nu] == 0 ||
              active_cols[nu].reached) {
            continue;
          }
          scratch.ref_ground_valid[nu] = 1;
          scratch.ref_ground_z[nu] = gz;
          scratch.ref_queue.push_back(packCellXY(nix, niy));
        }
      }
    }
  }

  // 4. Classify unreached occupied columns (TBB-parallel per row).
  const int req_free_cells =
      std::max(1, static_cast<int>(std::ceil(robot_h / map.resolution_z_)));
  std::atomic<bool> any_body_obs{false};
  if (cfg.min_body_obs_neighbors > 0) {
    scratch.raw_body_buf.resize(total);
  }

  auto classifyUnreachedRows = [&](int x_begin, int x_end) {
    bool local_body = false;
    const bool track_body = (cfg.min_body_obs_neighbors > 0);
    for (int ix = x_begin; ix < x_end; ++ix) {
      const size_t row_off = static_cast<size_t>(ix) * ny_sz;
      for (int iy = 0; iy < ny; ++iy) {
        const size_t idx = row_off + static_cast<size_t>(iy);
        ActiveColumn &ac = active_cols[idx];
        if (col_cnt[idx] == 0) {
          if (track_body) {
            scratch.raw_body_buf[idx] = 0;
          }
          continue;
        }
        const auto &cl = col_layers[idx];
        ac.observed = cl.count > 0;
        if (ac.observed)
          ac.observed_z = cl.layers[cl.count - 1].z_top;
        ac.valid = 1;
        if (ac.reached) {
          if (track_body) {
            scratch.raw_body_buf[idx] = 0;
          }
          continue;
        }
        const float ref_gz =
            scratch.ref_ground_valid[idx] ? scratch.ref_ground_z[idx] : rz_f;
        float body_z = 0.0f;
        if (findIntrusiveRun(cl, ref_gz, min_clear, robot_h, body_z)) {
          ac.has_body_obs = 1;
          ac.body_z = body_z;
          local_body = true;
          if (track_body) {
            scratch.raw_body_buf[idx] = 1;
          }
        } else {
          if (track_body) {
            scratch.raw_body_buf[idx] = 0;
          }
          if ((cl.layers[0].z_bot - ref_gz) >= robot_h - 1e-4f &&
              hasFreeGapBelow(cl.free_bits, cl.occ_closed,
                              static_cast<int>(cl.layers[0].lo_zi),
                              req_free_cells)) {
            ac.has_overhead = 1;
            ac.overhead_z = cl.layers[0].z_bot;
          }
        }
      }
    }
    if (local_body) {
      any_body_obs.store(true, std::memory_order_relaxed);
    }
  };

#ifdef ROG_TERRAIN_USE_TBB
  if (cfg.enable_parallel && nx >= 64) {
    tbb::parallel_for(tbb::blocked_range<int>(0, nx, 16),
                      [&](const tbb::blocked_range<int> &r) {
                        classifyUnreachedRows(r.begin(), r.end());
                      });
  } else
#endif
  {
    classifyUnreachedRows(0, nx);
  }

  // 5. Morphological denoising of BODY_OBSTACLE (drops lone 1-cell specks;
  //    TBB-parallel per row and skipped entirely if no body obstacles exist).
  if (cfg.min_body_obs_neighbors > 0 &&
      any_body_obs.load(std::memory_order_relaxed)) {
    auto denoiseBodyRows = [&](int x_begin, int x_end) {
      for (int ix = x_begin; ix < x_end; ++ix) {
        const size_t row_off = static_cast<size_t>(ix) * ny_sz;
        for (int iy = 0; iy < ny; ++iy) {
          const size_t idx = row_off + static_cast<size_t>(iy);
          if (!scratch.raw_body_buf[idx]) {
            continue;
          }
          int nbr_obs = 0;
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
              if (scratch.raw_body_buf[nrow + static_cast<size_t>(niy)]) {
                ++nbr_obs;
              }
            }
          }
          if (nbr_obs < cfg.min_body_obs_neighbors) {
            active_cols[idx].has_body_obs = 0;
          }
        }
      }
    };

#ifdef ROG_TERRAIN_USE_TBB
    if (cfg.enable_parallel && nx >= 64) {
      tbb::parallel_for(tbb::blocked_range<int>(0, nx, 16),
                        [&](const tbb::blocked_range<int> &r) {
                          denoiseBodyRows(r.begin(), r.end());
                        });
    } else
#endif
    {
      denoiseBodyRows(0, nx);
    }
  }

  // 6. Write reached active surface heights back into ring-indexed
  //    map.col_active_z_ for next-frame grazing-ground protection and decay.
  const float nan_f = std::numeric_limits<float>::quiet_NaN();
  auto writebackRows = [&](int x_begin, int x_end) {
    for (int ix = x_begin; ix < x_end; ++ix) {
      const int wx = core::VoxelBitboardMap::wrapCoord(map.origin_gx_ + ix, nx);
      const size_t row_off = static_cast<size_t>(ix) * ny_sz;
      const size_t ring_row = static_cast<size_t>(wx) * ny_sz;
      for (int iy = 0; iy < ny; ++iy) {
        const int wy =
            core::VoxelBitboardMap::wrapCoord(map.origin_gy_ + iy, ny);
        const size_t idx = row_off + static_cast<size_t>(iy);
        const size_t r_cidx = ring_row + static_cast<size_t>(wy);
        map.col_active_z_[r_cidx] =
            active_cols[idx].reached ? active_cols[idx].surface_z : nan_f;
      }
    }
  };

#ifdef ROG_TERRAIN_USE_TBB
  if (cfg.enable_parallel && nx >= 64) {
    tbb::parallel_for(tbb::blocked_range<int>(0, nx, 16),
                      [&](const tbb::blocked_range<int> &r) {
                        writebackRows(r.begin(), r.end());
                      });
  } else
#endif
  {
    writebackRows(0, nx);
  }
}

} // namespace semantics
} // namespace rog_terrain_perception
