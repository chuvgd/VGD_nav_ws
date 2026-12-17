#include "rog_terrain_perception/semantics/overhead_memory.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace rog_terrain_perception {
namespace semantics {

namespace {
inline uint64_t packKey(int gx, int gy) {
  return (static_cast<uint64_t>(static_cast<uint32_t>(gx)) << 32) |
         static_cast<uint64_t>(static_cast<uint32_t>(gy));
}
} // namespace

void OverheadMemory::apply(const OverheadMemoryContext &ctx,
                           const OverheadMemoryConfig &cfg,
                           std::vector<ColInfo> &cols) {
  if (!cfg.enabled || !ctx.z_world_lut || ctx.nx <= 0 || ctx.ny <= 0 ||
      ctx.nz <= 0) {
    return;
  }
  const size_t total =
      static_cast<size_t>(ctx.nx) * static_cast<size_t>(ctx.ny);
  if (cols.size() < total ||
      static_cast<int>(ctx.z_world_lut->size()) < ctx.nz) {
    return;
  }
  const int nz = ctx.nz;
  const double res = ctx.resolution;
  const auto &zl = *ctx.z_world_lut;
  const double now = ctx.stamp_sec;

  // Prune stale records periodically (not every frame).
  if (now - last_prune_ > 5.0) {
    last_prune_ = now;
    for (auto it = records_.begin(); it != records_.end();) {
      if (now - it->second.last_seen > cfg.lifetime_sec) {
        it = records_.erase(it);
      } else {
        ++it;
      }
    }
  }

  const auto highMaskAbove = [&](uint64_t occ, double bottom) {
    int lo = nz;
    for (int i = 0; i < nz; ++i) {
      if (zl[static_cast<size_t>(i)] + 1e-6 >= bottom) {
        lo = i;
        break;
      }
    }
    if (lo >= nz) {
      return uint64_t{0};
    }
    const uint64_t above = ~((uint64_t{1} << lo) - 1u);
    return occ & above;
  };

  // Pass 1: update the semantic memory from current overhead evidence.
  for (int ix = 0; ix < ctx.nx; ++ix) {
    const size_t row_off =
        static_cast<size_t>(ix) * static_cast<size_t>(ctx.ny);
    for (int iy = 0; iy < ctx.ny; ++iy) {
      const size_t idx = row_off + static_cast<size_t>(iy);
      ColInfo &ci = cols[idx];
      if (!ci.valid || !ci.has_overhead) {
        continue;
      }
      const double bottom = ci.first_overhead_pt.z();
      if (!(bottom > -1e6)) {
        continue;
      }
      const uint64_t high = highMaskAbove(ci.occ_mask, bottom - res);
      if (high == 0) {
        continue;
      }
      const uint64_t key = packKey(ctx.origin_gx + ix, ctx.origin_gy + iy);
      auto &rec = records_[key];
      const uint64_t overlap = rec.high_mask & high;
      const int rec_n = __builtin_popcountll(rec.high_mask);
      const int cur_n = __builtin_popcountll(high);
      const int ov_n = __builtin_popcountll(overlap);
      const bool same_structure =
          rec.views > 0 && ov_n > 0 && (2 * ov_n >= std::min(rec_n, cur_n));
      if (!same_structure) {
        rec = Record{high, bottom, ci.z_high, 1, now};
      } else {
        // A beam grows in the map as more of its length/height is observed;
        // accumulate the structure rather than resetting on z_high changes.
        rec.high_mask |= high;
        rec.bottom = std::min(rec.bottom, bottom);
        rec.z_high = std::max(rec.z_high, ci.z_high);
        if (rec.views < 1000) {
          ++rec.views;
        }
        rec.last_seen = now;
      }
    }
  }

  // Pass 2: matched stale BODY -> candidate, then require a component.
  std::vector<double> candidate(total,
                                std::numeric_limits<double>::quiet_NaN());
  for (int ix = 0; ix < ctx.nx; ++ix) {
    const size_t row_off =
        static_cast<size_t>(ix) * static_cast<size_t>(ctx.ny);
    for (int iy = 0; iy < ctx.ny; ++iy) {
      const size_t idx = row_off + static_cast<size_t>(iy);
      ColInfo &ci = cols[idx];
      if (!ci.valid || !ci.has_body_obs) {
        continue;
      }
      const uint64_t key = packKey(ctx.origin_gx + ix, ctx.origin_gy + iy);
      auto it = records_.find(key);
      if (it == records_.end()) {
        continue;
      }
      Record &rec = it->second;
      if (rec.views < cfg.min_views || now - rec.last_seen > cfg.lifetime_sec) {
        continue;
      }
      // The remembered high structure must still be present at a significant
      // overlap, but it does not have to be bit-identical (partial occlusion
      // and the growing observed height are normal across views).
      const uint64_t overlap = ci.occ_mask & rec.high_mask;
      const int rec_n = __builtin_popcountll(rec.high_mask);
      const int cur_n = __builtin_popcountll(rec.high_mask & ci.occ_mask);
      if (__builtin_popcountll(overlap) == 0 ||
          (2 * __builtin_popcountll(overlap) < std::min(rec_n, cur_n))) {
        continue;
      }
      // A current BODY that is genuinely below the remembered overhead is a
      // new low obstacle and must not be erased.
      if (ci.first_body_pt.z() + 0.10 < rec.bottom) {
        continue;
      }
      candidate[idx] = rec.bottom;
      rec.last_seen = now;
    }
  }

  // Component grouping of memory candidates.
  std::vector<uint8_t> visited(total, 0);
  std::vector<int> component;
  std::vector<int> queue;
  for (size_t seed = 0; seed < total; ++seed) {
    if (visited[seed] || std::isnan(candidate[seed])) {
      continue;
    }
    component.clear();
    queue.clear();
    visited[seed] = 1;
    queue.push_back(static_cast<int>(seed));
    for (size_t qi = 0; qi < queue.size(); ++qi) {
      const int cur = queue[qi];
      component.push_back(cur);
      const int ix = cur / ctx.ny;
      const int iy = cur % ctx.ny;
      const double zc = candidate[static_cast<size_t>(cur)];
      for (int dx = -1; dx <= 1; ++dx) {
        const int nx_i = ix + dx;
        if (nx_i < 0 || nx_i >= ctx.nx) {
          continue;
        }
        for (int dy = -1; dy <= 1; ++dy) {
          if (dx == 0 && dy == 0) {
            continue;
          }
          const int ny_i = iy + dy;
          if (ny_i < 0 || ny_i >= ctx.ny) {
            continue;
          }
          const int nidx = nx_i * ctx.ny + ny_i;
          if (visited[static_cast<size_t>(nidx)] ||
              std::isnan(candidate[static_cast<size_t>(nidx)])) {
            continue;
          }
          if (std::abs(candidate[static_cast<size_t>(nidx)] - zc) >
              cfg.z_tolerance) {
            continue;
          }
          visited[static_cast<size_t>(nidx)] = 1;
          queue.push_back(nidx);
        }
      }
    }
    if (static_cast<int>(component.size()) <
        std::max(1, cfg.min_component_cells)) {
      continue;
    }
    for (int idx : component) {
      ColInfo &ci = cols[static_cast<size_t>(idx)];
      ci.has_surface = false;
      ci.has_body_obs = false;
      ci.has_overhead = true;
      ci.first_overhead_pt =
          Eigen::Vector3d(ci.wx, ci.wy, candidate[static_cast<size_t>(idx)]);
    }
  }
}

} // namespace semantics
} // namespace rog_terrain_perception
