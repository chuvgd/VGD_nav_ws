#include "rog_terrain_perception/semantics/overhead_memory.hpp"

#include "rog_terrain_perception/semantics/component_grouping.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <limits>
#include <vector>

namespace rog_terrain_perception {
namespace semantics {

namespace {
inline uint64_t packKey(int gx, int gy) {
  return (static_cast<uint64_t>(static_cast<uint32_t>(gx)) << 32) |
         static_cast<uint64_t>(static_cast<uint32_t>(gy));
}

// Occupied world-Z voxel indices at/above z_floor.  Masks are window-relative
// (bit zi == origin_gz + zi), so the result is converted to absolute grid Z.
std::vector<int> occupiedWorldVoxels(uint64_t mask, int nz, int origin_gz,
                                     double z_floor,
                                     const std::vector<double> &zl) {
  std::vector<int> out;
  uint64_t m = mask;
  while (m != 0) {
    const int zi = __builtin_ctzll(m);
    m &= (m - 1);
    if (zi < 0 || zi >= nz) {
      continue;
    }
    if (zl[static_cast<size_t>(zi)] >= z_floor) {
      out.push_back(origin_gz + zi);
    }
  }
  return out;
}

int overlapCount(const std::vector<int> &a, const std::vector<int> &b) {
  size_t i = 0;
  size_t j = 0;
  int n = 0;
  while (i < a.size() && j < b.size()) {
    if (a[i] == b[j]) {
      ++n;
      ++i;
      ++j;
    } else if (a[i] < b[j]) {
      ++i;
    } else {
      ++j;
    }
  }
  return n;
}

// Same-structure test: both views must share a significant part of the smaller
// signature.  This tolerates partial occlusion and newly observed height.
bool structureOverlap(const std::vector<int> &rec, const std::vector<int> &cur,
                      int &overlap, int &rec_n, int &cur_n) {
  rec_n = static_cast<int>(rec.size());
  cur_n = static_cast<int>(cur.size());
  overlap = 0;
  if (rec_n <= 0 || cur_n <= 0) {
    return false;
  }
  overlap = overlapCount(rec, cur);
  return overlap > 0 && 2 * overlap >= std::min(rec_n, cur_n);
}

constexpr size_t kMaxRecordsPerColumn = 8;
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

  // Prune stale records periodically (not every frame).  A backward time jump
  // (new recording / node restart) must not keep old records around.
  if (std::isfinite(now) && (now < last_prune_ || now - last_prune_ > 5.0)) {
    last_prune_ = now;
    for (auto it = records_.begin(); it != records_.end();) {
      auto &list = it->second;
      list.erase(std::remove_if(list.begin(), list.end(),
                                [&](const Record &rec) {
                                  return now - rec.last_seen > cfg.lifetime_sec;
                                }),
                 list.end());
      if (list.empty()) {
        it = records_.erase(it);
      } else {
        ++it;
      }
    }
  }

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
      if (!std::isfinite(bottom)) {
        continue;
      }
      const std::vector<int> high =
          occupiedWorldVoxels(ci.occ_mask, nz, ctx.origin_gz, bottom - res, zl);
      if (high.empty()) {
        continue;
      }
      const uint64_t key = packKey(ctx.origin_gx + ix, ctx.origin_gy + iy);
      auto &list = records_[key];

      // Merge every record that shares high voxels with this observation.
      // Two views of the same physical structure (a beam and the slab above
      // it) share voxels and must stay one record; otherwise the structure is
      // re-created with views=1 over and over and memory recall collapses.
      // Voxel-disjoint structures at the same XY remain separate records.
      std::vector<int> matched;
      for (size_t k = 0; k < list.size(); ++k) {
        const Record &rec = list[k];
        if (rec.views <= 0 || rec.z_voxels.empty()) {
          continue;
        }
        int overlap = 0;
        int rec_n = 0;
        int cur_n = 0;
        if (structureOverlap(rec.z_voxels, high, overlap, rec_n, cur_n)) {
          matched.push_back(static_cast<int>(k));
        }
      }

      if (!matched.empty()) {
        // Use the record with the largest overlap as the base, then fold the
        // other overlapping records into it (keeping the lowest bottom and
        // highest z_high so the remembered layer spans what was observed).
        int best = matched.front();
        double best_ratio = -1.0;
        for (int k : matched) {
          const Record &rec = list[static_cast<size_t>(k)];
          int overlap = 0;
          int rec_n = 0;
          int cur_n = 0;
          structureOverlap(rec.z_voxels, high, overlap, rec_n, cur_n);
          const double ratio =
              static_cast<double>(overlap) /
              static_cast<double>(std::max(1, std::min(rec_n, cur_n)));
          if (ratio > best_ratio) {
            best_ratio = ratio;
            best = k;
          }
        }
        Record merged = list[static_cast<size_t>(best)];
        std::vector<int> merged_z;
        merged_z.reserve(merged.z_voxels.size() + high.size());
        std::set_union(merged.z_voxels.begin(), merged.z_voxels.end(),
                       high.begin(), high.end(), std::back_inserter(merged_z));
        for (int k : matched) {
          if (k == best) {
            continue;
          }
          const Record &other = list[static_cast<size_t>(k)];
          std::vector<int> tmp;
          tmp.reserve(merged_z.size() + other.z_voxels.size());
          std::set_union(merged_z.begin(), merged_z.end(),
                         other.z_voxels.begin(), other.z_voxels.end(),
                         std::back_inserter(tmp));
          merged_z.swap(tmp);
          merged.bottom = std::min(merged.bottom, other.bottom);
          merged.z_high = std::max(merged.z_high, other.z_high);
          merged.views = std::max(merged.views, other.views);
          merged.last_seen = std::max(merged.last_seen, other.last_seen);
        }
        merged.bottom = std::min(merged.bottom, bottom);
        merged.z_high = std::max(merged.z_high, ci.z_high);
        if (merged.views < 1000) {
          ++merged.views;
        }
        merged.last_seen = now;
        // Erase matched records except the base, then replace the base.
        for (auto it = matched.rbegin(); it != matched.rend(); ++it) {
          if (*it != best) {
            list.erase(list.begin() + static_cast<std::ptrdiff_t>(*it));
          }
        }
        // The base index shifted when records before it were erased.
        const int erased_before =
            static_cast<int>(std::count_if(matched.begin(), matched.end(),
                                           [best](int k) { return k < best; }));
        list[static_cast<size_t>(best - erased_before)] = std::move(merged);
      } else {
        Record rec;
        rec.z_voxels = high;
        rec.bottom = bottom;
        rec.z_high = ci.z_high;
        rec.views = 1;
        rec.last_seen = now;
        list.push_back(std::move(rec));
        // Bound growth if a flickering bottom keeps producing new layers.
        while (list.size() > kMaxRecordsPerColumn) {
          size_t worst = 0;
          for (size_t k = 0; k + 1 < list.size(); ++k) {
            if (list[k].last_seen < list[worst].last_seen) {
              worst = k;
            }
          }
          list.erase(list.begin() + static_cast<std::ptrdiff_t>(worst));
        }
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
      const double body_z = ci.first_body_pt.z();
      if (!std::isfinite(body_z)) {
        continue;
      }
      // Never erase a solid vertical wall: a remembered high structure above
      // it must not turn the wall's own robot-band occupancy into OVH.
      if (ci.body_from_solid) {
        continue;
      }
      // Preserve 23-degree ramps: on locally steep ground, do not select a
      // remembered overhead whose bottom would also clear the surface (that
      // surface is what keeps the slope STEEP).  A genuinely higher overhead
      // above a ramp still keeps its surface and may be restored.
      bool steep_ground = false;
      if (cfg.use_slope_guard && std::isfinite(ci.ground_z)) {
        double local_slope = 0.0;
        for (int dx = -1; dx <= 1; ++dx) {
          const int gx_n = ix + dx;
          if (gx_n < 0 || gx_n >= ctx.nx) {
            continue;
          }
          for (int dy = -1; dy <= 1; ++dy) {
            if (dx == 0 && dy == 0) {
              continue;
            }
            const int gy_n = iy + dy;
            if (gy_n < 0 || gy_n >= ctx.ny) {
              continue;
            }
            const ColInfo &nci = cols[static_cast<size_t>(gx_n) * ctx.ny +
                                      static_cast<size_t>(gy_n)];
            if (!nci.valid || !std::isfinite(nci.ground_z)) {
              continue;
            }
            const double dist =
                std::hypot(static_cast<double>(dx), static_cast<double>(dy)) *
                res;
            const double slope =
                std::abs(nci.ground_z - ci.ground_z) / std::max(dist, 1e-6);
            if (slope > local_slope) {
              local_slope = slope;
            }
          }
        }
        steep_ground = local_slope > cfg.max_surface_slope;
      }
      const uint64_t key = packKey(ctx.origin_gx + ix, ctx.origin_gy + iy);
      auto it = records_.find(key);
      if (it == records_.end()) {
        continue;
      }
      double best_bottom = std::numeric_limits<double>::quiet_NaN();
      double best_diff = std::numeric_limits<double>::infinity();
      int best_rec = -1;
      for (size_t k = 0; k < it->second.size(); ++k) {
        const Record &rec = it->second[k];
        if (rec.views < cfg.min_views ||
            now - rec.last_seen > cfg.lifetime_sec) {
          continue;
        }
        // A current BODY that is genuinely below the remembered overhead is a
        // new low obstacle and must not be erased.
        if (body_z + 0.10 < rec.bottom) {
          continue;
        }
        if (steep_ground && ci.has_surface &&
            !(ci.z_surf + cfg.z_tolerance < rec.bottom)) {
          continue;
        }
        const std::vector<int> cur_high = occupiedWorldVoxels(
            ci.occ_mask, nz, ctx.origin_gz, rec.bottom - res, zl);
        // Any still-present high voxel is enough to link the current BODY to
        // the remembered structure.  This intentionally matches the lenient
        // V5.0 recall behaviour: requiring a large fraction of the high mask
        // here dropped restored OVH frames on the 110 s simulation.
        if (overlapCount(rec.z_voxels, cur_high) <= 0) {
          continue;
        }
        // Pick the layer closest to the current BODY point.  This is what
        // keeps a low beam from borrowing an upper slab record (or vice versa)
        // when both exist at the same XY.
        const double diff = std::abs(body_z - rec.bottom);
        if (diff < best_diff) {
          best_diff = diff;
          best_bottom = rec.bottom;
          best_rec = static_cast<int>(k);
        }
      }
      if (best_rec >= 0) {
        candidate[idx] = best_bottom;
        it->second[static_cast<size_t>(best_rec)].last_seen = now;
      }
    }
  }

  // Component grouping of memory candidates.
  forEachCandidateComponent(candidate, ctx.nx, ctx.ny, cfg.z_tolerance,
                            [&](const std::vector<int> &component) {
                              if (static_cast<int>(component.size()) <
                                  std::max(1, cfg.min_component_cells)) {
                                return;
                              }
                              for (int idx : component) {
                                ColInfo &ci = cols[static_cast<size_t>(idx)];
                                const double bottom =
                                    candidate[static_cast<size_t>(idx)];
                                // Keep the column's surface evidence: on a ramp
                                // under an overhead structure the ground
                                // surface is what keeps the slope STEEP.  The
                                // final semantic is still TUNNEL_OVERHEAD
                                // (overhead takes precedence over surface), but
                                // its surface remains available to the slope
                                // context of neighbouring columns.
                                ci.has_body_obs = false;
                                ci.has_overhead = true;
                                ci.first_overhead_pt =
                                    Eigen::Vector3d(ci.wx, ci.wy, bottom);
                              }
                            });
}

} // namespace semantics
} // namespace rog_terrain_perception
