#include "rog_terrain_perception/core/sliding_voxel_map.hpp"

#include <algorithm>
#include <cmath>

#include "rog_terrain_perception/types/semantic_types.hpp"

namespace rog_terrain_perception {
namespace core {

void SlidingVoxelMap::initialize(const TerrainConfig &config) {
  config_ = config;
  resolution_ = config_.resolution;
  inv_resolution_ = 1.0 / resolution_;
  nx_ = std::max(
      20, static_cast<int>(std::round(config_.window_size_x / resolution_)));
  ny_ = std::max(
      20, static_cast<int>(std::round(config_.window_size_y / resolution_)));
  nz_ = std::clamp(
      static_cast<int>(std::round(config_.window_size_z / resolution_)), 10,
      64);
  half_nx_ = nx_ / 2;
  half_ny_ = ny_ / 2;
  window_initialized_ = false;
  frame_id_ = 1;

  const size_t total_cols = static_cast<size_t>(nx_) * static_cast<size_t>(ny_);
  const size_t total_voxels = total_cols * static_cast<size_t>(nz_);
  log_odds_.assign(total_voxels, 0);
  last_hit_frame_.assign(total_voxels, 0);
  last_miss_frame_.assign(total_voxels, 0);
  last_hit_time_.assign(total_voxels, 0.0f);
  last_miss_time_.assign(total_voxels, -1e6f);
  col_occ_count_.assign(total_cols, 0);
  obs_confirm_cnt_.assign(total_cols, 0);
  obs_active_.assign(total_cols, 0);
  obs_sem_.assign(total_cols, static_cast<uint8_t>(SemanticType::UNKNOWN));
  obs_z_.assign(total_cols, 0.0f);
  ov_confirm_cnt_.assign(total_cols, 0);
  ov_active_.assign(total_cols, 0);
  ov_z_.assign(total_cols, 0.0f);
  wz_lut_.resize(static_cast<size_t>(nz_));
  z_world_lut_.resize(static_cast<size_t>(nz_));
  cols_.resize(total_cols);
}

size_t SlidingVoxelMap::colIndex(int gx, int gy) const {

  const int wx = wrapCoord(gx, nx_);
  const int wy = wrapCoord(gy, ny_);
  return static_cast<size_t>(wx) * static_cast<size_t>(ny_) +
         static_cast<size_t>(wy);
}

void SlidingVoxelMap::clearVoxel(int gx, int gy, int gz) {

  const int wx = wrapCoord(gx, nx_);
  const int wy = wrapCoord(gy, ny_);
  const int wz = wrapCoord(gz, nz_);
  const size_t cidx = static_cast<size_t>(wx) * static_cast<size_t>(ny_) +
                      static_cast<size_t>(wy);
  const size_t idx = cidx * static_cast<size_t>(nz_) + static_cast<size_t>(wz);
  if (log_odds_[idx] >= config_.l_occ_thresh && col_occ_count_[cidx] > 0) {
    col_occ_count_[cidx]--;
  }
  log_odds_[idx] = 0;
  last_hit_frame_[idx] = 0;
  last_miss_frame_[idx] = 0;
  last_hit_time_[idx] = 0.0f;
  last_miss_time_[idx] = -1e6f;
}

void SlidingVoxelMap::clearSelfCylinder(double rx, double ry, double rz) {

  const int r_cells =
      static_cast<int>(std::ceil(config_.self_filter_radius * inv_resolution_));
  const int cx = static_cast<int>(std::floor(rx * inv_resolution_));
  const int cy = static_cast<int>(std::floor(ry * inv_resolution_));
  const int z_lo = std::max(
      origin_gz_, static_cast<int>(std::floor((rz + 0.05) * inv_resolution_)));
  const int z_hi =
      std::min(origin_gz_ + nz_ - 1,
               static_cast<int>(std::floor((rz + config_.self_filter_height) *
                                           inv_resolution_)));
  if (z_lo > z_hi) {
    return;
  }

  const double r_sq = config_.self_filter_radius * config_.self_filter_radius;
  const int x_lo = std::max(origin_gx_, cx - r_cells);
  const int x_hi = std::min(origin_gx_ + nx_ - 1, cx + r_cells);
  const int y_lo = std::max(origin_gy_, cy - r_cells);
  const int y_hi = std::min(origin_gy_ + ny_ - 1, cy + r_cells);

  for (int gx = x_lo; gx <= x_hi; ++gx) {
    const double wx = (static_cast<double>(gx) + 0.5) * resolution_;
    const double dx = wx - rx;
    for (int gy = y_lo; gy <= y_hi; ++gy) {
      const double wy = (static_cast<double>(gy) + 0.5) * resolution_;
      const double dy = wy - ry;
      if (dx * dx + dy * dy > r_sq) {
        continue;
      }
      const size_t cidx = colIndex(gx, gy);
      obs_confirm_cnt_[cidx] = 0;
      obs_active_[cidx] = 0;
      ov_confirm_cnt_[cidx] = 0;
      ov_active_[cidx] = 0;
      if (col_occ_count_[cidx] == 0) {
        continue;
      }
      const size_t base_idx = cidx * static_cast<size_t>(nz_);
      for (int gz = z_lo; gz <= z_hi; ++gz) {
        const size_t vidx = base_idx + static_cast<size_t>(wrapCoord(gz, nz_));
        if (log_odds_[vidx] >= config_.l_occ_thresh &&
            col_occ_count_[cidx] > 0) {
          col_occ_count_[cidx]--;
        }
        if (log_odds_[vidx] > 0) {
          log_odds_[vidx] = 0;
          last_hit_time_[vidx] = 0.0f;
        }
      }
    }
  }
}

void SlidingVoxelMap::slideWindow(int new_gx, int new_gy, int new_gz) {

  if (!window_initialized_) {
    origin_gx_ = new_gx;
    origin_gy_ = new_gy;
    origin_gz_ = new_gz;
    window_initialized_ = true;
    return;
  }

  const int dx = new_gx - origin_gx_;
  const int dy = new_gy - origin_gy_;
  const int dz = new_gz - origin_gz_;

  if (std::abs(dx) >= nx_ || std::abs(dy) >= ny_ || std::abs(dz) >= nz_) {
    std::fill(log_odds_.begin(), log_odds_.end(), 0);
    std::fill(last_hit_frame_.begin(), last_hit_frame_.end(), 0);
    std::fill(last_miss_frame_.begin(), last_miss_frame_.end(), 0);
    std::fill(last_hit_time_.begin(), last_hit_time_.end(), 0.0f);
    std::fill(last_miss_time_.begin(), last_miss_time_.end(), -1e6f);
    std::fill(col_occ_count_.begin(), col_occ_count_.end(), 0);
    std::fill(obs_confirm_cnt_.begin(), obs_confirm_cnt_.end(), 0);
    std::fill(obs_active_.begin(), obs_active_.end(), 0);
    std::fill(obs_sem_.begin(), obs_sem_.end(),
              static_cast<uint8_t>(SemanticType::UNKNOWN));
    std::fill(ov_confirm_cnt_.begin(), ov_confirm_cnt_.end(), 0);
    std::fill(ov_active_.begin(), ov_active_.end(), 0);
    origin_gx_ = new_gx;
    origin_gy_ = new_gy;
    origin_gz_ = new_gz;
    return;
  }

  if (dx > 0) {
    for (int x = origin_gx_; x < origin_gx_ + dx; ++x)
      for (int y = origin_gy_; y < origin_gy_ + ny_; ++y) {
        const size_t cidx = colIndex(x, y);
        obs_confirm_cnt_[cidx] = 0;
        obs_active_[cidx] = 0;
        ov_confirm_cnt_[cidx] = 0;
        ov_active_[cidx] = 0;
        for (int z = origin_gz_; z < origin_gz_ + nz_; ++z)
          clearVoxel(x, y, z);
      }
  } else if (dx < 0) {
    for (int x = origin_gx_ + nx_ + dx; x < origin_gx_ + nx_; ++x)
      for (int y = origin_gy_; y < origin_gy_ + ny_; ++y) {
        const size_t cidx = colIndex(x, y);
        obs_confirm_cnt_[cidx] = 0;
        obs_active_[cidx] = 0;
        ov_confirm_cnt_[cidx] = 0;
        ov_active_[cidx] = 0;
        for (int z = origin_gz_; z < origin_gz_ + nz_; ++z)
          clearVoxel(x, y, z);
      }
  }

  if (dy > 0) {
    for (int x = new_gx; x < new_gx + nx_; ++x)
      for (int y = origin_gy_; y < origin_gy_ + dy; ++y) {
        const size_t cidx = colIndex(x, y);
        obs_confirm_cnt_[cidx] = 0;
        obs_active_[cidx] = 0;
        ov_confirm_cnt_[cidx] = 0;
        ov_active_[cidx] = 0;
        for (int z = origin_gz_; z < origin_gz_ + nz_; ++z)
          clearVoxel(x, y, z);
      }
  } else if (dy < 0) {
    for (int x = new_gx; x < new_gx + nx_; ++x)
      for (int y = origin_gy_ + ny_ + dy; y < origin_gy_ + ny_; ++y) {
        const size_t cidx = colIndex(x, y);
        obs_confirm_cnt_[cidx] = 0;
        obs_active_[cidx] = 0;
        ov_confirm_cnt_[cidx] = 0;
        ov_active_[cidx] = 0;
        for (int z = origin_gz_; z < origin_gz_ + nz_; ++z)
          clearVoxel(x, y, z);
      }
  }

  if (dz > 0) {
    for (int x = new_gx; x < new_gx + nx_; ++x)
      for (int y = new_gy; y < new_gy + ny_; ++y)
        for (int z = origin_gz_; z < origin_gz_ + dz; ++z)
          clearVoxel(x, y, z);
  } else if (dz < 0) {
    for (int x = new_gx; x < new_gx + nx_; ++x)
      for (int y = new_gy; y < new_gy + ny_; ++y)
        for (int z = origin_gz_ + nz_ + dz; z < origin_gz_ + nz_; ++z)
          clearVoxel(x, y, z);
  }

  origin_gx_ = new_gx;
  origin_gy_ = new_gy;
  origin_gz_ = new_gz;
}

} // namespace core
} // namespace rog_terrain_perception
