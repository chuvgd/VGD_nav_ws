#include "rog_terrain_perception/pipeline/terrain_pipeline.hpp"
#include <algorithm>
#include <cmath>

namespace rog_terrain_perception::pipeline {
namespace {
constexpr unsigned kMinVotes = 2;
constexpr size_t kMaxCells = 65536;
uint64_t key(int x, int y) {
  return (uint64_t(uint32_t(x)) << 32) | uint32_t(y);
}
} // namespace

void TerrainPipeline::observeStructures(double stamp, double rx, double ry,
                                        double rz) {
  const double dz = map_.resolution_z_;
  const double clearance = config_.robot_height + config_.clearance_margin;
  const double grade =
      std::hypot(multi_layer_scratch_.grade_x, multi_layer_scratch_.grade_y);
  for (size_t i = 0; i < sem_grid_.size(); ++i) {
    const auto kind = sem_grid_[i];
    // Long-term structure memory is dedicated to overhead beams (TUNNEL_OVERHEAD),
    // which suffer from distance/viewing-angle misclassification on approach/exit.
    // Drop-off lips rely on short-term drop_hold_sec instead so noise cannot latch.
    if (kind != SemanticType::TUNNEL_OVERHEAD)
      continue;
    const auto &a = active_cols_[i];
    const auto &cl = multi_layer_scratch_.col_layers[i];
    const int x = map_.origin_gx_ + int(i / map_.ny_);
    const int y = map_.origin_gy_ + int(i % map_.ny_);
    const size_t ring = map_.colIndex(x, y);
    float floor = 0.f;
    float z = 0.f;
    int bin = 0;
    if (cl.count == 2 && cl.layers[0].passable_headroom) {
      // Case 1: Measured floor (layer 0) + overhead beam (layer 1) with
      // observed free-space rays between them (supports thick beams).
      const int gap_lo = static_cast<int>(cl.layers[0].hi_zi) + 1;
      const int gap_hi = static_cast<int>(cl.layers[1].lo_zi) - 1;
      if (gap_hi - gap_lo + 1 < 2)
        continue;
      const uint64_t gap_mask =
          ((uint64_t{1} << (gap_hi + 1)) - (uint64_t{1} << gap_lo));
      const uint64_t gap_free = cl.free_bits & gap_mask;
      if (!(gap_free & (gap_free >> 1)) && !cl.has_sparse_gap)
        continue;
      floor = cl.layers[0].z_top;
      z = cl.layers[1].z_bot;
      bin = cl.layers[1].lo_zi;
    } else if (cl.count == 1 && a.has_overhead && a.reached &&
               map_.ov_active_[ring] && grade < .18 &&
               std::abs(a.surface_z - static_cast<float>(rz)) < dz &&
               std::hypot((x + .5) * map_.resolution_ - rx,
                          (y + .5) * map_.resolution_ - ry) < .8) {
      // Case 2: Confirmed near-field passable beam directly above the robot's
      // flat ground datum (handles virtual-floor bridge on immediate beam exit).
      floor = std::max(static_cast<float>(rz), a.surface_z);
      z = cl.layers[0].z_bot;
      bin = cl.layers[0].lo_zi;
    } else {
      continue;
    }
    if (z - floor < clearance)
      continue;
    const auto freshAt = [&](size_t column) {
      for (int k = std::max(0, bin - 1); k <= std::min(map_.nz_ - 1, bin + 1);
           ++k)
        if ((map_.col_occ_bits_[column] & (uint64_t{1} << k)) &&
            map_.voxels_[column * map_.nz_ + map_.wz_lut_[k]].last_frame ==
                (0x80u | map_.frame_tag_))
          return true;
      return false;
    };
    if (!freshAt(ring))
      continue;
    auto id = key(x, y);
    if (structures_.size() >= kMaxCells && !structures_.count(id))
      continue;
    auto &s = structures_[id];
    const unsigned init_votes =
        (cl.count == 1 && map_.ov_active_[ring]) ? kMinVotes : 1u;
    if (!s.votes || stamp - s.last_hit > config_.structure_memory_sec ||
        (s.votes < kMinVotes && stamp - s.last_hit > 2.) || s.kind != kind ||
        std::abs(s.floor - floor) > 2 * dz || std::abs(s.bottom - z) > 2 * dz) {
      s = {x, y, kind, floor, z, stamp, init_votes};
    } else if (stamp - s.last_hit >= .02) {
      s.floor = .75f * s.floor + .25f * floor;
      s.bottom = .75f * s.bottom + .25f * z;
      s.last_hit = stamp;
      s.votes = std::min(kMinVotes, s.votes + 1);
    }
  }
}

void TerrainPipeline::recallStructures(double stamp) {
  const double dz = map_.resolution_z_;
  const double clearance = config_.robot_height + config_.clearance_margin;
  for (auto it = structures_.begin(); it != structures_.end();) {
    const auto &s = it->second;
    const double age = stamp - s.last_hit;
    if (age > config_.structure_memory_sec ||
        (s.votes < kMinVotes && age > 2.)) {
      it = structures_.erase(it);
      continue;
    }
    auto current = it++;
    const int x = s.gx - map_.origin_gx_, y = s.gy - map_.origin_gy_;
    if (x < 0 || y < 0 || x >= map_.nx_ || y >= map_.ny_ || s.votes < kMinVotes)
      continue;
    const size_t i = size_t(x) * map_.ny_ + y;
    auto &a = active_cols_[i];
    auto &label = sem_grid_[i];
    const auto &cl = multi_layer_scratch_.col_layers[i];
    const bool new_layer = a.has_surface && a.from_real_layer &&
                           std::abs(a.surface_z - s.floor) > 2 * dz;
    // Require a present matching beam. Never clear a missing observation,
    // a new low return, or an obstacle intruding below the remembered beam.
    if (!cl.count)
      continue;
    const auto &base = cl.layers[0];
    if (cl.count > 2 || (cl.count == 2 && !base.passable_headroom) ||
        (base.z_top >= s.floor + config_.min_clearance &&
         base.z_bot < s.floor + clearance)) {
      structures_.erase(current);
      continue;
    }
    // Rescue the remembered beam when viewing angle/distance causes the floor
    // under it to be unobserved (cl.count == 1) and ref_gz falls back to a
    // higher ramp chassis height. Safety is guaranteed above: base.z_bot is
    // strictly >= s.floor + clearance and matches the remembered beam bottom.
    if (cl.count != 1 || new_layer || base.z_bot < s.floor + clearance ||
        std::abs(base.z_bot - s.bottom) > 2 * dz ||
        (label != SemanticType::BODY_OBSTACLE &&
         label != SemanticType::UNKNOWN))
      continue;
    a.recalled_beam = true;
    a.has_body_obs = 0;
    a.has_overhead = 1;
    a.overhead_z = base.z_bot;
    label = SemanticType::TUNNEL_OVERHEAD;
  }
}
} // namespace rog_terrain_perception::pipeline
