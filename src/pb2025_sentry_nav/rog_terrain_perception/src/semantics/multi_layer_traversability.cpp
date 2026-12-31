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

// A curb or side wall can form a staircase of successively higher returns.
// Never seed or extend a ramp through a face thicker than a diagonal ramp
// sample when it also rises faster than an axial neighbor.
struct FaceLimits {
  float rise;
  float thickness;
  float contact;
};

inline bool findClosestPassableLayer(const ColumnLayers &cl, float ref_z,
                                     float max_dz, const FaceLimits &face,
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
    if (L.z_top > ref_z + face.rise + 1e-4f &&
        (L.z_top - L.z_bot) >= face.thickness - 1e-4f &&
        L.z_bot <= ref_z + face.contact + 1e-4f) {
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
        cl.has_sparse_gap = false;
        cl.supported_bases = 0;
        cl.free_bits = map.col_free_bits_[cidx];
        if (occ_raw == 0) {
          cl.count = 0;
          cl.occ_closed = 0;
          if (cnt_ptr) {
            cnt_ptr[idx] = 0;
          }
          continue;
        }

        const auto profile = measureVerticalProfile(
            occ_raw, cfg.sparse_beam_evidence ? cl.free_bits : 0, nz, gap_cells,
            kMaxColumnLayers);
        cl.has_sparse_gap = profile.has_sparse_gap;
        cl.occ_closed = profile.connected;

        const auto bounds = [&](int zi) {
          return map.hit_bounds_[cidx * nz + map.wz_lut_[zi]];
        };
        uint64_t m = profile.connected;
        uint8_t n = 0;
        while (m != 0 && n < kMaxColumnLayers) {
          const int lo = __builtin_ctzll(m);
          const uint64_t shifted = m >> lo;
          const int run_len =
              (shifted == ~uint64_t{0}) ? (nz - lo) : __builtin_ctzll(~shifted);
          const int hi = std::min(nz - 1, lo + run_len - 1);
          if ((profile.paired_hits >> lo) & 1u)
            cl.supported_bases |= 1u << n;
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
  const float axial_rise = static_cast<float>(
      map.resolution_ * std::tan(cfg.max_slope_deg * M_PI / 180.0));
  // The lower and upper observed faces each round out by at most one bin.
  const float two_bins = 2.0f * res_z / 16.0f;
  const FaceLimits face{
      std::min(res_z, axial_rise),
      std::min(min_clear, std::sqrt(2.0f) * axial_rise + two_bins), res_z};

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

  // A large step must land on a surface, not just the thin outline of a
  // side wall. Two non-collinear neighboring hits support a 2D patch.
  const auto hasLandingSupport = [&](int x, int y, float top, float from) {
    if (top - from <= face.thickness)
      return true;
    int px = 0, py = 0;
    for (int i = std::max(0, x - 1); i <= std::min(nx - 1, x + 1); ++i) {
      for (int j = std::max(0, y - 1); j <= std::min(ny - 1, y + 1); ++j) {
        if (i == x && j == y)
          continue;
        const auto &column = col_layers[static_cast<size_t>(i) * ny_sz + j];
        for (int k = 0; k < column.count; ++k) {
          const auto &a = column.layers[k];
          if (a.passable_headroom && a.z_top - a.z_bot <= face.thickness &&
              std::abs(a.z_top - top) <= axial_rise + two_bins) {
            if (px * (j - y) != py * (i - x))
              return true;
            px = i - x;
            py = j - y;
            break;
          }
        }
      }
    }
    return false;
  };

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
      if (cl.count > 0 && findClosestPassableLayer(cl, rz_f, step_h, face, k) &&
          hasLandingSupport(ix, iy, cl.layers[k].z_top, rz_f)) {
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

  const int req_free_cells =
      std::max(1, static_cast<int>(std::ceil(robot_h / map.resolution_z_)));
  // A ray below a suspended return contradicts a raised floor propagated
  // across an occlusion. Test the raycast free bits rather than the gap-filled
  // occupancy.
  const auto hasFreeRayBelow = [&](const ColumnLayers &column) {
    const int lo = column.layers[0].lo_zi;
    const int start = std::max(0, lo - req_free_cells);
    const auto mask = (uint64_t{1} << lo) - (uint64_t{1} << start);
    return (column.free_bits & mask) != 0;
  };
  // Unified suspended-band check: a thin elevated run above the robot datum
  // backed by >=3 matching columns with raycast-confirmed free space beneath.
  const auto suspendedBand = [&](int ix, int iy, float z) {
    int votes = 0;
    for (int x = std::max(0, ix - 2); x <= std::min(nx - 1, ix + 2); ++x) {
      for (int y = std::max(0, iy - 2); y <= std::min(ny - 1, iy + 2); ++y) {
        const auto &c = col_layers[x * ny_sz + y];
        if (c.count != 1)
          continue;
        const auto &layer = c.layers[0];
        if (std::abs(layer.z_bot - z) <= min_clear &&
            layer.z_top - layer.z_bot <= cfg.column_gap_fill &&
            hasFreeRayBelow(c) && ++votes >= 3)
          return true;
      }
    }
    return false;
  };

  const auto isSuspendedBand = [&](int x, int y, const ColumnLayers &c) {
    const auto &l = c.layers[0];
    return c.count == 1 && l.z_bot - rz_f > min_clear + res_z &&
           l.z_top - l.z_bot <= cfg.column_gap_fill &&
           std::hypot((x + map.origin_gx_ + .5) * map.resolution_ - r_x,
                      (y + map.origin_gy_ + .5) * map.resolution_ - r_y) >
               cfg.tunnel_gap_max_dist &&
           hasFreeRayBelow(c) && suspendedBand(x, y, l.z_bot);
  };
  // A virtual bridge over missing returns can inherit the height of a
  // wall. On elevated re-entry require measured support, even if the last
  // virtual step itself is flat. Long gaps need a patch spanning both axes.
  const auto supportsReentry = [&](int x, int y, float top, float from,
                                   int gap) {
    if (!cfg.sparse_beam_evidence || !gap || top <= rz_f + min_clear + res_z)
      return hasLandingSupport(x, y, top, from);
    if (!hasLandingSupport(x, y, top, rz_f))
      return false;
    if (gap * map.resolution_ < .25)
      return true;
    int xmin = x, xmax = x, ymin = y, ymax = y;
    for (int i = std::max(0, x - 2); i <= std::min(nx - 1, x + 2); ++i) {
      for (int j = std::max(0, y - 2); j <= std::min(ny - 1, y + 2); ++j) {
        const auto &c = col_layers[i * ny_sz + j];
        if (!c.count)
          continue;
        const auto &l = c.layers[0];
        if (!l.passable_headroom || l.z_top - l.z_bot > face.thickness ||
            std::abs(l.z_top - top) > step_h)
          continue;
        xmin = std::min(xmin, i);
        xmax = std::max(xmax, i);
        ymin = std::min(ymin, j);
        ymax = std::max(ymax, j);
      }
    }
    return xmax - xmin >= 2 && ymax - ymin >= 2;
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
    // A thin floor return straddling the robot's ground datum can have a
    // high outlier on top. Do not carry that peak across unobserved cells
    // under a beam. Keep measured surfaces and measured headroom unchanged.
    float gap_floor = gz_cur;
    if (cur_is_real &&
        (cx - rix) * (cx - rix) + (cy - riy) * (cy - riy) <= seed_r * seed_r) {
      const auto &layer = col_layers[cur_u].layers[cur_layer];
      if (layer.z_bot <= rz_f && gz_cur >= rz_f &&
          gz_cur - layer.z_bot <= res_z &&
          std::abs(0.5f * (gz_cur + layer.z_bot) - rz_f) <= two_bins) {
        gap_floor = rz_f;
      }
    }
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
          // A newly reached measured floor resets the gap budget. A cell
          // visited earlier from farther away can now have a shorter path.
          // Only relax the same floor; never transfer reach across levels.
          const bool visited = scratch.visited_layer_mask[nu] != 0;
          if (visited &&
              (cur_gap + 1 >= scratch.gap_dist[nu] ||
               std::abs(active_cols[nu].surface_z - gap_floor) > two_bins))
            continue;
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
          if (!visited)
            nac.surface_z = gap_floor;
          scratch.gap_queue.push_back(packState(nix, niy, kVirtualGapLayer));
          continue;
        }

        const auto &cl_n = col_layers[nu];

        // Try stepping onto a real passable vertical layer first.
        int nk = -1;
        if (findClosestPassableLayer(cl_n, gz_cur, dz_limit, face, nk) &&
            supportsReentry(nix, niy, cl_n.layers[nk].z_top, gz_cur, cur_gap) &&
            !isSuspendedBand(nix, niy, cl_n)) {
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
  std::atomic<bool> any_body_obs{false};
  if (cfg.min_body_obs_neighbors > 0) {
    scratch.raw_body_buf.resize(total);
  }

  // Unified crest-landing veto: when climbing a navigable ramp, a thin
  // horizontal plateau ahead at the extrapolated crest height is left UNKNOWN
  // rather than misclassified as a solid BODY_OBSTACLE.
  const auto isCrestLanding = [&](int ix, int iy, const VerticalLayer &run,
                                  float ref_gz, double range, double climb) {
    const double grade = std::hypot(scratch.grade_x, scratch.grade_y);
    if (grade <= .12 || grade > std::tan(cfg.max_slope_deg * M_PI / 180.) ||
        std::abs(ref_gz - rz_f) >= 1.5f * res_z)
      return false;
    const bool near_crest =
        range < 1.25 ||
        (range < 1.50 && climb < 1.25 * grade && climb >= 0.7 * range * grade);
    if (!near_crest || run.z_top - run.z_bot > min_clear)
      return false;
    const float center = .5f * (run.z_bot + run.z_top);
    if (center < rz_f + step_h - res_z ||
        center > rz_f + cfg.max_landing_rise + res_z)
      return false;
    const int radius = static_cast<int>(std::ceil(.35 * inv_res_xy));
    std::vector<float> levels;
    for (int x = std::max(0, ix - radius); x <= std::min(nx - 1, ix + radius);
         ++x)
      for (int y = std::max(0, iy - radius); y <= std::min(ny - 1, iy + radius);
           ++y) {
        const auto &c = col_layers[x * ny_sz + y];
        if (!c.count)
          continue;
        const auto &l = c.layers[0];
        if (l.z_bot < center - step_h && l.z_top >= center - step_h - min_clear)
          return false;
        if (l.passable_headroom && l.z_top - l.z_bot <= min_clear &&
            std::abs(l.z_top - center) < step_h)
          levels.push_back(.5f * (l.z_top + l.z_bot));
      }
    if (levels.size() * map.resolution_ * map.resolution_ < .10)
      return false;
    auto mid = levels.begin() + levels.size() / 2;
    std::nth_element(levels.begin(), mid, levels.end());
    const float rise = *mid - rz_f;
    if (rise <= step_h || rise >= cfg.max_landing_rise ||
        climb < rise - two_bins || std::abs(*mid - center) > res_z ||
        run.z_top > *mid + step_h)
      return false;
    const auto support =
        std::count_if(levels.begin(), levels.end(), [&](float z) {
          return std::abs(z - *mid) <= .5f * res_z;
        });
    return support * map.resolution_ * map.resolution_ >= .10 &&
           4 * size_t(support) >= 3 * levels.size();
  };
  const auto measuredFloor = [&](int ix, int iy, int radius = 2) {
    for (int x = std::max(0, ix - radius); x <= std::min(nx - 1, ix + radius);
         ++x)
      for (int y = std::max(0, iy - radius); y <= std::min(ny - 1, iy + radius);
           ++y)
        if (active_cols[x * ny_sz + y].from_real_layer)
          return true;
    return false;
  };
  // At a ramp entrance the chassis and the floor below a beam can be on
  // different levels. Recover the lower reference only from measured floor
  // patches and rays passing below the return. Never seed BFS from this.
  const auto suspendedAboveFloor = [&](int x, int y, const ColumnLayers &cl,
                                       ActiveColumn &ac) {
    const auto &base = cl.layers[0];
    const bool paired = cl.count == 2 && base.passable_headroom &&
                        base.z_top - base.z_bot <= res_z;
    if (!paired && cl.count != 1)
      return false;
    const auto &beam = cl.layers[paired ? 1 : 0];
    if (beam.z_bot < rz_f - step_h || beam.z_top - beam.z_bot > robot_h ||
        (ac.has_surface && ac.surface_z < beam.z_bot))
      return false;
    // Require free space in this column, or at least two adjacent height-matched
    // beam columns with consecutive free rays underneath (handles sparse rosette
    // misses on 1-2 columns of a passable beam while keeping strict obstacle vetoes).
    const int lo = beam.lo_zi;
    const uint64_t below = ((uint64_t{1} << lo) - 1) &
                           (~uint64_t{0} << std::max(0, lo - req_free_cells));
    const uint64_t rays = cl.free_bits & below;
    int nbr_free_beams = 0;
    if (!(rays & (rays >> 1))) {
      for (int u = std::max(0, x - 1); u <= std::min(nx - 1, x + 1); ++u)
        for (int v = std::max(0, y - 1); v <= std::min(ny - 1, y + 1); ++v) {
          if (u == x && v == y)
            continue;
          const auto &n = col_layers[u * ny_sz + v];
          if (n.count == 1) {
            const auto &nb = n.layers[0];
            if (std::abs(nb.z_bot - beam.z_bot) <= res_z &&
                nb.z_top - nb.z_bot <= robot_h) {
              const uint64_t nr = n.free_bits & below;
              if (nr & (nr >> 1))
                ++nbr_free_beams;
            }
          } else if (n.count == 2 && n.layers[0].passable_headroom) {
            const auto &nb = n.layers[1];
            if (std::abs(nb.z_bot - beam.z_bot) <= res_z) {
              const uint64_t nr = n.free_bits & below;
              if (nr & (nr >> 1))
                ++nbr_free_beams;
            }
          }
        }
    }
    if (!rays && nbr_free_beams < 2)
      return false;

    float floor = paired ? base.z_top : -std::numeric_limits<float>::infinity();
    int support = 0, paired_support = 0;
    float low = std::numeric_limits<float>::infinity();
    int x0 = 0, y0 = 0, dx = 0, dy = 0;
    bool spans_area = false;
    const int radius = std::clamp(int(.25 * inv_res_xy + .5), 1, 6);
    for (int u = std::max(0, x - radius); u <= std::min(nx - 1, x + radius);
         ++u)
      for (int v = std::max(0, y - radius); v <= std::min(ny - 1, y + radius);
           ++v) {
        const auto &n = col_layers[u * ny_sz + v];
        if (!n.count)
          continue;
        const auto &f = n.layers[0];
        if (f.z_top - f.z_bot > res_z || f.z_top >= beam.z_bot - min_clear)
          continue;
        if (paired && std::abs(f.z_top - base.z_top) > res_z)
          continue;
        if (n.count > 1 && !f.passable_headroom)
          return false;
        if (n.count == 2 && f.has_ceiling && n.has_sparse_gap)
          ++paired_support;
        low = std::min(low, f.z_top);
        floor = std::max(floor, f.z_top);
        if (support == 0) {
          x0 = u;
          y0 = v;
        } else if (support == 1) {
          dx = u - x0;
          dy = v - y0;
        } else if ((u - x0) * dy != (v - y0) * dx) {
          spans_area = true;
        }
        ++support;
      }
    if (!(rays & (rays >> 1)) && !paired_support && nbr_free_beams < 2)
      return false;
    if (!spans_area || floor - low > 2 * res_z ||
        beam.z_bot - floor < robot_h || beam.z_bot - floor > 2 * robot_h)
      return false;
    // Only borrowed floor heights need a neighbourhood veto. Keep the veto
    // tight (1 cell = 5cm) so side walls supporting an 80cm-wide beam do not
    // poison passable beam columns 15-20cm inward, while boxes under the beam
    // still veto their own columns and immediate border.
    if (!paired) {
      const int veto_r = 1;
      for (int u = std::max(0, x - veto_r); u <= std::min(nx - 1, x + veto_r);
           ++u)
        for (int v = std::max(0, y - veto_r); v <= std::min(ny - 1, y + veto_r);
             ++v) {
          const auto &n = col_layers[u * ny_sz + v];
          if (n.count && n.layers[0].z_bot > floor + res_z &&
              n.layers[0].z_bot < floor + robot_h &&
              n.layers[0].z_top >= floor + min_clear)
            return false;
        }
    }
    // An unconnected patch establishes clearance, not reachable ground.
    // Defer changing BFS ground fields until neighbouring floor queries finish.
    ac.has_overhead = 1;
    ac.overhead_z = beam.z_bot;
    ac.observed = paired;
    ac.observed_z = paired ? base.z_top : 0.f;
    return true;
  };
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
        if (cfg.sparse_beam_evidence && !ac.has_overhead &&
            suspendedAboveFloor(ix, iy, cl, ac)) {
          if (track_body)
            scratch.raw_body_buf[idx] = 0;
          continue;
        }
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
          const int gx = map.origin_gx_ + ix, gy = map.origin_gy_ + iy;
          const double dx = (gx + .5) * map.resolution_ - r_x,
                       dy = (gy + .5) * map.resolution_ - r_y;
          const double range = std::hypot(dx, dy);
          const auto &run = cl.layers[0];
          const double climb = dx * scratch.grade_x + dy * scratch.grade_y;
          const bool landing =
              cl.count == 1 &&
              isCrestLanding(ix, iy, run, ref_gz, range, climb);
          // Far-range suspended band with confirmed free rays underneath:
          // leave UNKNOWN until closer rather than falsely blocking.
          const bool unresolved =
              cl.count == 1 && range > cfg.tunnel_gap_max_dist &&
              run.z_bot - rz_f > min_clear + res_z &&
              run.z_top - run.z_bot <= cfg.column_gap_fill &&
              !measuredFloor(ix, iy) && ref_gz >= rz_f - res_z &&
              hasFreeRayBelow(cl) && suspendedBand(ix, iy, run.z_bot);
          if (landing || unresolved) {
            if (track_body)
              scratch.raw_body_buf[idx] = 0;
            continue;
          }
          const size_t ring = map.colIndex(gx, gy);
          ac.has_body_obs = ActiveColumn::SupportedBody;
          ac.body_z = body_z;
          // A single occupied height bin can survive several sparse scans.
          // Only a new hit may advance confirmation for this thin return.
          if (cfg.sparse_beam_evidence && cl.count == 1 &&
              run.lo_zi == run.hi_zi) {
            const auto &cell =
                map.voxels_[ring * map.nz_ + map.wz_lut_[run.lo_zi]];
            if (cell.last_frame != (0x80u | map.frame_tag_))
              ac.has_body_obs = ActiveColumn::CachedBody;
          }
          // Without a measured floor, the lower face determines intrusion.
          // An old minimum or a new hit above the collision envelope
          // cannot independently confirm a distant obstacle.
          if (cfg.sparse_beam_evidence && cl.count == 1 &&
              range > cfg.tunnel_gap_max_dist &&
              run.z_bot > rz_f + min_clear + res_z &&
              run.z_top - run.z_bot <= cfg.column_gap_fill &&
              !measuredFloor(ix, iy)) {
            const auto &base =
                map.voxels_[ring * map.nz_ + map.wz_lut_[run.lo_zi]];
            if (base.last_frame != (0x80u | map.frame_tag_)) {
              ac.has_body_obs = ActiveColumn::CachedBody;
              // A second return inside the collision envelope supports a
              // solid face even if it landed above the lowest measured bin.
              for (int zi = run.lo_zi + 1; zi <= run.hi_zi; ++zi) {
                if (map.z_world_lut_[zi] + .5 * res_z > ref_gz + robot_h)
                  break;
                const auto &hit = map.voxels_[ring * map.nz_ + map.wz_lut_[zi]];
                if (hit.last_frame == (0x80u | map.frame_tag_)) {
                  ac.has_body_obs = ActiveColumn::SupportedBody;
                  break;
                }
              }
            }
          }
          // A detached, single-bin intrusion can survive in the map after
          // one scan. Do not count its cache age as independent evidence.
          // Dense faces and low steps keep normal temporal confirmation.
          if (cl.has_sparse_gap && cl.count > 1) {
            for (int k = 1; k < cl.count; ++k) {
              const auto &layer = cl.layers[k];
              if (body_z < layer.z_bot || body_z > layer.z_top ||
                  (cl.supported_bases & (1u << k)) ||
                  !hasFreeGapBelow(cl.free_bits, cl.occ_closed, layer.lo_zi, 3))
                continue;
              const auto &cell =
                  map.voxels_[ring * map.nz_ + map.wz_lut_[layer.lo_zi]];
              if (cell.last_frame != (0x80u | map.frame_tag_))
                ac.has_body_obs = ActiveColumn::CachedBody;
              break;
            }
          }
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

  // All parallel readers of BFS floor evidence have finished.
  if (cfg.sparse_beam_evidence) {
    for (auto &ac : active_cols)
      if (ac.has_overhead && ac.has_surface && ac.surface_z >= ac.overhead_z)
        ac.reached = ac.has_surface = ac.from_real_layer = 0;

    // 4b. Bounded 2-pass horizontal overhead-beam continuity:
    // If an isolated beam-edge column (cl.count == 1, beam-like thickness)
    // missed a free ray underneath and fell back to BODY_OBSTACLE, promote it
    // to TUNNEL_OVERHEAD when an adjacent confirmed overhead beam column sits
    // at the exact same bottom height (within res_z). Floor-touching walls,
    // boxes (z_bot << overhead_z), and low beams (no matching overhead seed)
    // are never promoted.
    if (any_body_obs.load(std::memory_order_relaxed)) {
      std::vector<size_t> to_promote;
      for (int pass = 0; pass < 2; ++pass) {
        to_promote.clear();
        for (int ix = 0; ix < nx; ++ix) {
          const size_t row_off = static_cast<size_t>(ix) * ny_sz;
          for (int iy = 0; iy < ny; ++iy) {
            const size_t idx = row_off + static_cast<size_t>(iy);
            const ActiveColumn &ac = active_cols[idx];
            if (!ac.has_body_obs || ac.has_overhead)
              continue;
            const auto &cl = col_layers[idx];
            if (cl.count != 1)
              continue;
            const auto &run = cl.layers[0];
            if (run.z_top - run.z_bot > robot_h)
              continue;
            bool match_overhead = false;
            constexpr int kDirs[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
            for (const auto &d : kDirs) {
              const int nix = ix + d[0], niy = iy + d[1];
              if (nix < 0 || nix >= nx || niy < 0 || niy >= ny)
                continue;
              const ActiveColumn &nac =
                  active_cols[static_cast<size_t>(nix) * ny_sz + niy];
              if (nac.has_overhead && !nac.has_body_obs &&
                  run.z_bot >= nac.overhead_z - 0.5f * res_z &&
                  run.z_bot <= nac.overhead_z + res_z) {
                match_overhead = true;
                break;
              }
            }
            if (match_overhead)
              to_promote.push_back(idx);
          }
        }
        if (to_promote.empty())
          break;
        for (size_t idx : to_promote) {
          auto &ac = active_cols[idx];
          ac.has_body_obs = 0;
          ac.has_overhead = 1;
          ac.overhead_z = col_layers[idx].layers[0].z_bot;
          if (cfg.min_body_obs_neighbors > 0)
            scratch.raw_body_buf[idx] = 0;
        }
      }
    }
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
