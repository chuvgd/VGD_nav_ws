#include "rog_terrain_perception/core/voxel_bitboard_map.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#ifdef ROG_TERRAIN_USE_TBB
#include <tbb/parallel_for.h>
#endif

#include "rog_terrain_perception/types/semantic_types.hpp"

namespace rog_terrain_perception {
namespace core {

void VoxelBitboardMap::initialize(const TerrainConfig &config) {
  config_ = config;
  resolution_ = std::max(0.02, config_.resolution);
  inv_resolution_ = 1.0 / resolution_;
  resolution_z_ = (config_.resolution_z > 1e-4)
                      ? std::max(0.01, config_.resolution_z)
                      : resolution_;
  inv_resolution_z_ = 1.0 / resolution_z_;

  nx_ = std::max(
      20, static_cast<int>(std::round(config_.window_size_x / resolution_)));
  ny_ = std::max(
      20, static_cast<int>(std::round(config_.window_size_y / resolution_)));
  requested_nz_ =
      static_cast<int>(std::round(config_.window_size_z / resolution_z_));
  nz_ = std::clamp(requested_nz_, 10, 64);
  nz_clamped_ = (requested_nz_ != nz_);
  z_valid_mask_ = (nz_ >= 64) ? ~uint64_t{0} : ((uint64_t{1} << nz_) - 1);
  half_nx_ = nx_ / 2;
  half_ny_ = ny_ / 2;
  window_initialized_ = false;
  frame_tag_ = 0;

  const size_t total_cols = static_cast<size_t>(nx_) * static_cast<size_t>(ny_);
  const size_t total_voxels = total_cols * static_cast<size_t>(nz_);
  const float nan_f = std::numeric_limits<float>::quiet_NaN();

  voxels_.assign(total_voxels, VoxelCell{});
  hit_bounds_.assign(total_voxels, 0xf0);
  col_occ_bits_.assign(total_cols, 0);
  col_free_bits_.assign(total_cols, 0);
  col_active_z_.assign(total_cols, nan_f);

  obs_confirm_cnt_.assign(total_cols, 0);
  obs_active_.assign(total_cols, 0);
  obs_sem_.assign(total_cols, static_cast<uint8_t>(SemanticType::UNKNOWN));
  obs_z_.assign(total_cols, 0.0f);
  drop_until_.assign(total_cols, 0.0);
  ov_confirm_cnt_.assign(total_cols, 0);
  ov_active_.assign(total_cols, 0);
  ov_z_.assign(total_cols, 0.0f);
  ov_stamp_.assign(total_cols, 0.0);

  wz_lut_.resize(static_cast<size_t>(nz_));
  z_world_lut_.resize(static_cast<size_t>(nz_));
}

void VoxelBitboardMap::updateConfig(const TerrainConfig &config) {
  config_ = config;
}

void VoxelBitboardMap::reset() {
  const float nan_f = std::numeric_limits<float>::quiet_NaN();
  std::fill(voxels_.begin(), voxels_.end(), VoxelCell{});
  std::fill(col_occ_bits_.begin(), col_occ_bits_.end(), uint64_t{0});
  std::fill(col_free_bits_.begin(), col_free_bits_.end(), uint64_t{0});
  std::fill(col_active_z_.begin(), col_active_z_.end(), nan_f);
  std::fill(obs_confirm_cnt_.begin(), obs_confirm_cnt_.end(), uint8_t{0});
  std::fill(obs_active_.begin(), obs_active_.end(), uint8_t{0});
  std::fill(obs_sem_.begin(), obs_sem_.end(),
            static_cast<uint8_t>(SemanticType::UNKNOWN));
  std::fill(drop_until_.begin(), drop_until_.end(), 0.0);
  std::fill(obs_z_.begin(), obs_z_.end(), 0.0f);
  std::fill(ov_confirm_cnt_.begin(), ov_confirm_cnt_.end(), uint8_t{0});
  std::fill(ov_active_.begin(), ov_active_.end(), uint8_t{0});
  std::fill(ov_z_.begin(), ov_z_.end(), 0.0f);
  window_initialized_ = false;
  frame_tag_ = 0;
}

uint8_t VoxelBitboardMap::nextFrameTag() {
  if (frame_tag_ >= 127) {
    // Clear 7-bit frame tags once every 127 frames (~5s) to prevent aliasing.
    for (auto &cell : voxels_) {
      // 0x80 is never a valid hit (tags start at 1). Preserve only
      // misses from frame 127 without aliasing a future frame.
      cell.last_frame = cell.last_frame == 127 ? 0x80 : 0;
    }
    frame_tag_ = 1;
  } else {
    ++frame_tag_;
  }
  return frame_tag_;
}

bool VoxelBitboardMap::markHit(int gx, int gy, int gz, uint8_t frame_tag,
                               uint16_t cur_tick, double fraction) {
  const int local_zi = gz - origin_gz_;
  if (local_zi < 0 || local_zi >= nz_) {
    return false;
  }
  const size_t cidx = colIndex(gx, gy);
  const size_t vidx =
      cidx * static_cast<size_t>(nz_) + static_cast<size_t>(wrapCoord(gz, nz_));
  VoxelCell &cell = voxels_[vidx];
  const uint8_t hit_tag = static_cast<uint8_t>(0x80u | frame_tag);
  // Bound the solid conservatively; the first hit also resets recycled slots.
  const bool repeat = cell.last_frame == hit_tag;
  int low = 15, high = 0; // Empty interval for index-only hits.
  if (fraction >= 0.0) {
    low = high = std::clamp(static_cast<int>(fraction * 16), 0, 15);
  }
  if (repeat) {
    low = std::min(low, hit_bounds_[vidx] >> 4);
    high = std::max(high, hit_bounds_[vidx] & 15);
  }
  hit_bounds_[vidx] = static_cast<uint8_t>((low << 4) | high);
  if (cell.last_frame == hit_tag) {
    return false;
  }
  cell.last_frame = hit_tag;
  cell.hit_tick = cur_tick;
  const int l_max = std::min(127, config_.l_max);
  const int next =
      std::min(l_max, static_cast<int>(cell.log_odds) + config_.l_hit);
  cell.log_odds = static_cast<int8_t>(next);

  const uint64_t bit = uint64_t{1} << local_zi;
  if (next >= config_.l_occ_thresh) {
    col_occ_bits_[cidx] |= bit;
    col_free_bits_[cidx] &= ~bit;
  } else if (next >= 0) {
    col_free_bits_[cidx] &= ~bit;
  }
  return true;
}

void VoxelBitboardMap::applyMiss(size_t cidx, int local_zi, size_t vidx,
                                 uint8_t frame_tag) {
  VoxelCell &cell = voxels_[vidx];
  const uint8_t hit_tag = static_cast<uint8_t>(0x80u | frame_tag);
  if (cell.last_frame == hit_tag || cell.last_frame == frame_tag) {
    return;
  }
  const bool consecutive_miss =
      cell.last_frame == (frame_tag == 1 ? 0x80 : frame_tag - 1);
  cell.last_frame = frame_tag;
  const int l_min = std::max(-127, config_.l_min);
  const int prev = static_cast<int>(cell.log_odds);
  if (prev <= l_min) {
    return;
  }
  int next = std::max(l_min, prev - config_.l_miss_ray);
  // A saturated hit can otherwise remain unknown after two independent
  // traversals. Keep the first miss reversible and never overrule a hit.
  if (config_.sparse_beam_evidence && consecutive_miss && prev > 0 &&
      next >= 0 && next < config_.l_occ_thresh && config_.l_miss_ray > 0)
    next = std::max(l_min, -1);
  cell.log_odds = static_cast<int8_t>(next);

  const uint64_t bit = uint64_t{1} << local_zi;
  if (next < config_.l_occ_thresh) {
    col_occ_bits_[cidx] &= ~bit;
  }
  if (next < 0) {
    col_free_bits_[cidx] |= bit;
  }
}

void VoxelBitboardMap::clearSelfCylinder(double rx, double ry, double rz) {
  if (!window_initialized_) {
    return;
  }
  const int r_cells =
      static_cast<int>(std::ceil(config_.self_filter_radius * inv_resolution_));
  const int cx = static_cast<int>(std::floor(rx * inv_resolution_));
  const int cy = static_cast<int>(std::floor(ry * inv_resolution_));
  const int z_lo =
      std::max(origin_gz_,
               static_cast<int>(std::floor((rz + 0.05) * inv_resolution_z_)));
  const int z_hi =
      std::min(origin_gz_ + nz_ - 1,
               static_cast<int>(std::floor((rz + config_.self_filter_height) *
                                           inv_resolution_z_)));
  if (z_lo > z_hi) {
    return;
  }

  const double r_sq = config_.self_filter_radius * config_.self_filter_radius;
  const int x_lo = std::max(origin_gx_, cx - r_cells);
  const int x_hi = std::min(origin_gx_ + nx_ - 1, cx + r_cells);
  const int y_lo = std::max(origin_gy_, cy - r_cells);
  const int y_hi = std::min(origin_gy_ + ny_ - 1, cy + r_cells);
  const size_t ny_sz = static_cast<size_t>(ny_);
  const size_t nz_sz = static_cast<size_t>(nz_);

  for (int gx = x_lo; gx <= x_hi; ++gx) {
    const double wx = (static_cast<double>(gx) + 0.5) * resolution_;
    const double dx = wx - rx;
    const size_t wx_row = static_cast<size_t>(wrapCoord(gx, nx_)) * ny_sz;
    for (int gy = y_lo; gy <= y_hi; ++gy) {
      const double wy = (static_cast<double>(gy) + 0.5) * resolution_;
      const double dy = wy - ry;
      if (dx * dx + dy * dy > r_sq) {
        continue;
      }
      const size_t cidx = wx_row + static_cast<size_t>(wrapCoord(gy, ny_));
      // The temporal filter expires confirmed lips separately from self hits.
      if (drop_until_[cidx] == 0.) {
        obs_confirm_cnt_[cidx] = 0;
        obs_active_[cidx] = 0;
      }

      const size_t base_idx = cidx * nz_sz;
      uint64_t clear_mask = 0;
      for (int gz = z_lo; gz <= z_hi; ++gz) {
        const size_t vidx = base_idx + static_cast<size_t>(wrapCoord(gz, nz_));
        VoxelCell &cell = voxels_[vidx];
        if (cell.log_odds > 0) {
          cell.log_odds = 0;
          cell.last_frame = 0;
          cell.hit_tick = 0;
          clear_mask |= (uint64_t{1} << (gz - origin_gz_));
        }
      }
      col_occ_bits_[cidx] &= ~clear_mask;
    }
  }
}

void VoxelBitboardMap::slideWindow(int new_gx, int new_gy, int new_gz) {
  if (!window_initialized_) {
    origin_gx_ = new_gx;
    origin_gy_ = new_gy;
    origin_gz_ = new_gz;
    window_initialized_ = true;
    refreshZLut();
    return;
  }

  const int dx = new_gx - origin_gx_;
  const int dy = new_gy - origin_gy_;
  const int dz = new_gz - origin_gz_;
  if (dx == 0 && dy == 0 && dz == 0) {
    return;
  }

  if (std::abs(dx) >= nx_ || std::abs(dy) >= ny_ || std::abs(dz) >= nz_) {
    reset();
    window_initialized_ = true;
    origin_gx_ = new_gx;
    origin_gy_ = new_gy;
    origin_gz_ = new_gz;
    refreshZLut();
    return;
  }

  const size_t ny_sz = static_cast<size_t>(ny_);
  const size_t nz_sz = static_cast<size_t>(nz_);
  const size_t total_cols = static_cast<size_t>(nx_) * ny_sz;
  const float nan_f = std::numeric_limits<float>::quiet_NaN();

  auto clearWholeColumn = [&](size_t cidx) {
    col_occ_bits_[cidx] = 0;
    col_free_bits_[cidx] = 0;
    col_active_z_[cidx] = nan_f;
    obs_confirm_cnt_[cidx] = 0;
    obs_active_[cidx] = 0;
    obs_sem_[cidx] = static_cast<uint8_t>(SemanticType::UNKNOWN);
    obs_z_[cidx] = 0.0f;
    drop_until_[cidx] = 0.0;
    ov_confirm_cnt_[cidx] = 0;
    ov_active_[cidx] = 0;
    ov_z_[cidx] = 0.0f;
    const size_t base = cidx * nz_sz;
    std::fill_n(voxels_.begin() + static_cast<std::ptrdiff_t>(base), nz_sz,
                VoxelCell{});
  };

  if (dx != 0) {
    const int x_start = (dx > 0) ? origin_gx_ : (origin_gx_ + nx_ + dx);
    const int x_end = (dx > 0) ? (origin_gx_ + dx) : (origin_gx_ + nx_);
    for (int x = x_start; x < x_end; ++x) {
      const size_t wx_row = static_cast<size_t>(wrapCoord(x, nx_)) * ny_sz;
      for (size_t wy = 0; wy < ny_sz; ++wy) {
        clearWholeColumn(wx_row + wy);
      }
    }
  }

  if (dy != 0) {
    const int y_start = (dy > 0) ? origin_gy_ : (origin_gy_ + ny_ + dy);
    const int y_end = (dy > 0) ? (origin_gy_ + dy) : (origin_gy_ + ny_);
    for (int y = y_start; y < y_end; ++y) {
      const size_t wy = static_cast<size_t>(wrapCoord(y, ny_));
      for (size_t wx = 0; wx < static_cast<size_t>(nx_); ++wx) {
        clearWholeColumn(wx * ny_sz + wy);
      }
    }
  }

  if (dz != 0) {
    const int z_start = (dz > 0) ? origin_gz_ : (origin_gz_ + nz_ + dz);
    const int z_end = (dz > 0) ? (origin_gz_ + dz) : (origin_gz_ + nz_);
    for (int z = z_start; z < z_end; ++z) {
      const size_t wz = static_cast<size_t>(wrapCoord(z, nz_));
      for (size_t cidx = 0; cidx < total_cols; ++cidx) {
        voxels_[cidx * nz_sz + wz] = VoxelCell{};
      }
    }
    // Shift local-Z 64-bit column bitboards in one fast contiguous pass.
    if (dz > 0) {
      for (size_t cidx = 0; cidx < total_cols; ++cidx) {
        col_occ_bits_[cidx] >>= dz;
        col_free_bits_[cidx] >>= dz;
      }
    } else {
      const int shift = -dz;
      for (size_t cidx = 0; cidx < total_cols; ++cidx) {
        col_occ_bits_[cidx] = (col_occ_bits_[cidx] << shift) & z_valid_mask_;
        col_free_bits_[cidx] = (col_free_bits_[cidx] << shift) & z_valid_mask_;
      }
    }
  }

  origin_gx_ = new_gx;
  origin_gy_ = new_gy;
  origin_gz_ = new_gz;
  refreshZLut();
}

void VoxelBitboardMap::refreshZLut() {
  for (int i = 0; i < nz_; ++i) {
    const int gz = origin_gz_ + i;
    wz_lut_[static_cast<size_t>(i)] = wrapCoord(gz, nz_);
    z_world_lut_[static_cast<size_t>(i)] =
        (static_cast<double>(gz) + 0.5) * resolution_z_;
  }
}

void VoxelBitboardMap::applySparseDecay(double r_z, uint16_t cur_tick,
                                        double decay_dt) {
  // Count score boundaries crossed since the previous pass. Quantize
  // cumulative decay, never the per-frame increment (which can be < 1).
  struct Fade {
    int keep, clear, budget;
    int loss(int age) const {
      if (age <= keep || clear <= keep)
        return 0;
      return (age - keep) * budget / (clear - keep);
    }
  };
  auto ticks = [](double seconds) {
    return static_cast<int>(std::lround(std::clamp(seconds, 0., 655.35) * 100));
  };
  const int budget = std::max(1, config_.l_max - config_.l_occ_thresh + 1);
  const Fade ground{ticks(config_.ground_decay_keep),
                    ticks(config_.ground_decay_clear), budget};
  const Fade body{ticks(config_.body_decay_keep),
                  ticks(config_.body_decay_clear), budget};
  const int elapsed = ticks(decay_dt);
  if (!ground.clear && !body.clear)
    return;

  const size_t total_cols = static_cast<size_t>(nx_) * static_cast<size_t>(ny_);
  const size_t nz_sz = static_cast<size_t>(nz_);
  const double min_clear = config_.min_clearance;
  const int occ_thresh = config_.l_occ_thresh;

  auto processRange = [&](size_t begin_c, size_t end_c) {
    for (size_t cidx = begin_c; cidx < end_c; ++cidx) {
      uint64_t occ = col_occ_bits_[cidx];
      if (occ == 0) {
        continue;
      }
      const size_t base_idx = cidx * nz_sz;
      const float prev_gz = col_active_z_[cidx];
      const bool has_prev_gz = std::isfinite(prev_gz);
      const double ground_cut_z =
          has_prev_gz ? (static_cast<double>(prev_gz) + min_clear)
                      : (r_z + min_clear);

      uint64_t remaining = occ;
      uint64_t m = occ;
      while (m != 0) {
        const int zi = __builtin_ctzll(m);
        m &= (m - 1);
        const size_t vidx =
            base_idx + static_cast<size_t>(wz_lut_[static_cast<size_t>(zi)]);
        VoxelCell &cell = voxels_[vidx];
        const double wz = z_world_lut_[static_cast<size_t>(zi)];
        const bool is_ground = (wz <= ground_cut_z);
        const Fade &fade = is_ground ? ground : body;
        if (!fade.clear)
          continue;
        // Unsigned subtraction also covers a 16-bit tick rollover.
        const int age = static_cast<uint16_t>(cur_tick - cell.hit_tick);
        if (age < fade.clear) {
          const int step = fade.loss(age) - fade.loss(age - elapsed);
          const int decayed = static_cast<int>(cell.log_odds) - step;
          if (decayed >= occ_thresh) {
            cell.log_odds = static_cast<int8_t>(decayed);
            continue;
          }
        }
        cell.log_odds = 0;
        cell.hit_tick = 0;
        remaining &= ~(uint64_t{1} << zi);
      }
      col_occ_bits_[cidx] = remaining;
    }
  };

#ifdef ROG_TERRAIN_USE_TBB
  if (config_.enable_parallel && total_cols >= 4096) {
    tbb::parallel_for(tbb::blocked_range<size_t>(0, total_cols, 1024),
                      [&](const tbb::blocked_range<size_t> &r) {
                        processRange(r.begin(), r.end());
                      });
  } else
#endif
  {
    processRange(0, total_cols);
  }
}

} // namespace core
} // namespace rog_terrain_perception
