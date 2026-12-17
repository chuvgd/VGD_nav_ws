#include "rog_terrain_perception/semantics/overhead_components.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include "rog_terrain_perception/semantics/column_features.hpp"

namespace rog_terrain_perception {
namespace semantics {

namespace {
inline uint64_t bitAt(int i) { return uint64_t{1} << i; }
} // namespace

void classifyOverheadComponents(const OverheadComponentContext &ctx,
                                const OverheadComponentConfig &cfg,
                                std::vector<ColInfo> &cols) {
  if (!cfg.enabled || !ctx.z_world_lut || ctx.nx <= 0 || ctx.ny <= 0 ||
      ctx.nz <= 0) {
    return;
  }
  const int nz = ctx.nz;
  const size_t total =
      static_cast<size_t>(ctx.nx) * static_cast<size_t>(ctx.ny);
  if (cols.size() < total) {
    return;
  }
  const auto &z_world_lut = *ctx.z_world_lut;
  if (static_cast<int>(z_world_lut.size()) < nz) {
    return;
  }
  const int gap_fill_cells =
      std::max(0, static_cast<int>(std::lround(cfg.gap_fill / ctx.resolution)));
  const double required_clearance =
      cfg.robot_height + cfg.min_clearance + cfg.clearance_margin;

  // Per-column candidate: an occupied run whose P1 BODY belongs to that run
  // and which has a known-free vertical gap and a lower occupied surface.
  const double nan = std::numeric_limits<double>::quiet_NaN();
  std::vector<double> candidate_bottom(total, nan);
  for (size_t idx = 0; idx < total; ++idx) {
    const ColInfo &ci = cols[idx];
    if (!ci.valid || !ci.has_body_obs || ci.occ_mask == 0) {
      continue;
    }
    const uint64_t closed = closeVerticalMask(ci.occ_mask, nz, gap_fill_cells);
    if (closed == 0) {
      continue;
    }
    const double body_z = ci.first_body_pt.z();
    double best_bottom = nan;
    double best_diff = std::numeric_limits<double>::infinity();

    int zi = 0;
    while (zi < nz) {
      if ((closed & bitAt(zi)) == 0) {
        ++zi;
        continue;
      }
      const int lo = zi;
      while (zi < nz && (closed & bitAt(zi)) != 0) {
        ++zi;
      }
      // The free gap immediately below this run.  Stop at unknown or any
      // occupied voxel; an unknown region is not evidence of clearance.
      int p = lo - 1;
      int gap_cells = 0;
      while (p >= 0) {
        const bool known = (ci.known_mask & bitAt(p)) != 0;
        const bool occupied = (closed & bitAt(p)) != 0;
        if (!known || occupied) {
          break;
        }
        ++gap_cells;
        --p;
      }
      // The lower floor does not have to be visible in the same column: a
      // beam may span a tunnel whose floor is occluded or only observed in
      // neighbouring columns.  Known free clearance is the essential evidence.
      if (gap_cells <= 0) {
        continue;
      }
      if (static_cast<double>(gap_cells) * ctx.resolution + 1e-9 <
          required_clearance) {
        continue;
      }
      const double bottom = z_world_lut[static_cast<size_t>(lo)];
      // Do not discard a real low obstacle that sits below this high run.
      // P1's first BODY point must be at/above the run's bottom.
      if (body_z + 0.10 < bottom) {
        continue;
      }
      const double diff = std::abs(body_z - bottom);
      if (diff < best_diff) {
        best_diff = diff;
        best_bottom = bottom;
      }
    }
    candidate_bottom[idx] = best_bottom;
    if (!std::isnan(best_bottom)) {
      cols[idx].free_overhead_candidate = true;
      cols[idx].free_gap_below = static_cast<float>(best_bottom);
    }
  }

  // Require a component of several adjacent columns at a consistent bottom
  // height.  Isolated one-cell artifacts and single thin noisemakers are left
  // with the P1 classification.
  std::vector<uint8_t> visited(total, 0);
  std::vector<int> component;
  std::vector<int> queue;
  const int min_cells = std::max(1, cfg.min_component_cells);
  for (size_t seed = 0; seed < total; ++seed) {
    if (visited[seed] || std::isnan(candidate_bottom[seed])) {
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
      const double zc = candidate_bottom[static_cast<size_t>(cur)];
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
              std::isnan(candidate_bottom[static_cast<size_t>(nidx)])) {
            continue;
          }
          if (std::abs(candidate_bottom[static_cast<size_t>(nidx)] - zc) >
              cfg.z_tolerance) {
            continue;
          }
          visited[static_cast<size_t>(nidx)] = 1;
          queue.push_back(nidx);
        }
      }
    }
    if (static_cast<int>(component.size()) < min_cells) {
      continue;
    }
    for (int idx : component) {
      ColInfo &ci = cols[static_cast<size_t>(idx)];
      // The component is an overhead structure, not a floor/slope surface.
      // Clearing has_surface prevents the slope/drop stage from reclassifying
      // the same column from the (possibly incorrect) ground reference.
      ci.has_surface = false;
      ci.has_body_obs = false;
      ci.has_overhead = true;
      ci.free_overhead_component = true;
      ci.first_overhead_pt = Eigen::Vector3d(
          ci.wx, ci.wy, candidate_bottom[static_cast<size_t>(idx)]);
    }
  }
}

} // namespace semantics
} // namespace rog_terrain_perception
