#include "rog_terrain_perception/semantics/overhead_components.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include "rog_terrain_perception/semantics/column_features.hpp"
#include "rog_terrain_perception/semantics/component_grouping.hpp"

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
  std::vector<uint8_t> candidate_robot_ground(total, 0);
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
    bool best_robot_ground = false;
    const int lowest_occupied_zi = __builtin_ctzll(closed);
    const bool robot_ground_ok = cfg.use_robot_ground && ctx.has_robot_ground &&
                                 std::isfinite(ctx.robot_ground_z);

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
      bool enough_clearance =
          gap_cells > 0 &&
          static_cast<double>(gap_cells) * ctx.resolution + 1e-9 >=
              required_clearance;
      const double bottom = z_world_lut[static_cast<size_t>(lo)];
      // A tunnel beam can have no known-free voxel directly below it because
      // the tunnel floor is occluded on the far side of the entrance.  If this
      // is the column's LOWEST occupied run (no occupied support underneath)
      // and it already floats at least the required clearance above the floor
      // the robot is standing on, treat it as an overhead structure.  Solid
      // walls/steps/boxes have their lowest run anchored at the floor and do
      // not qualify; the component requirement still applies below.
      bool used_robot_ground = false;
      if (!enough_clearance && robot_ground_ok && lo == lowest_occupied_zi) {
        const double required_robot_clearance =
            cfg.robot_height + cfg.min_clearance +
            cfg.robot_ground_clearance_margin;
        const double clearance = bottom - ctx.robot_ground_z;
        if (clearance + 1e-9 >= required_robot_clearance) {
          enough_clearance = true;
          used_robot_ground = true;
        }
      }
      if (!enough_clearance) {
        continue;
      }
      // Do not discard a real low obstacle that sits below this high run.
      // P1's first BODY point must be at/above the run's bottom.
      if (body_z + 0.10 < bottom) {
        continue;
      }
      const double diff = std::abs(body_z - bottom);
      if (diff < best_diff) {
        best_diff = diff;
        best_bottom = bottom;
        best_robot_ground = used_robot_ground;
      }
    }
    candidate_bottom[idx] = best_bottom;
    if (!std::isnan(best_bottom)) {
      cols[idx].free_overhead_candidate = true;
      candidate_robot_ground[idx] = best_robot_ground ? 1 : 0;
    }
  }

  // Require a component of several adjacent columns at a consistent bottom
  // height.  Isolated one-cell artifacts and single thin noisemakers are left
  // with the P1 classification.
  const int min_cells = std::max(1, cfg.min_component_cells);
  forEachCandidateComponent(
      candidate_bottom, ctx.nx, ctx.ny, cfg.z_tolerance,
      [&](const std::vector<int> &component) {
        int robot_ground_count = 0;
        for (int idx : component) {
          robot_ground_count +=
              candidate_robot_ground[static_cast<size_t>(idx)];
        }
        const int required_cells =
            robot_ground_count > 0
                ? std::max(1, cfg.robot_ground_min_component_cells)
                : min_cells;
        if (static_cast<int>(component.size()) < required_cells) {
          return;
        }
        for (int idx : component) {
          ColInfo &ci = cols[static_cast<size_t>(idx)];
          // The component is an overhead structure, not a floor/slope surface.
          // Clear has_surface when it is part of the same high layer, but keep
          // a genuinely separate ground surface well below it: on a 23-degree
          // ramp beneath a beam that ground is what keeps the slope STEEP.
          const double bottom = candidate_bottom[static_cast<size_t>(idx)];
          ci.has_surface =
              ci.has_surface && (ci.z_surf + cfg.z_tolerance < bottom);
          ci.has_body_obs = false;
          ci.has_overhead = true;
          ci.free_overhead_component = true;
          ci.first_overhead_pt = Eigen::Vector3d(ci.wx, ci.wy, bottom);
        }
      });
}

} // namespace semantics
} // namespace rog_terrain_perception
