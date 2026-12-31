#ifndef ROG_TERRAIN_PERCEPTION__CORE__VOXEL_BITBOARD_MAP_HPP_
#define ROG_TERRAIN_PERCEPTION__CORE__VOXEL_BITBOARD_MAP_HPP_

#include <cstdint>
#include <vector>

#include "rog_terrain_perception/config/terrain_config.hpp"

namespace rog_terrain_perception {
namespace core {

// Compact 4-byte voxel cell (13.8 MB for 12x12x3m @ 5cm, L3-cache resident).
// At 240x240x60 (5cm, 12x12x3m), total voxel storage is 13.8 MB (fits in L3).
// `last_frame` encodes:
//   - bit 7 (0x80): 1 = hit on frame (last_frame & 0x7F), 0 = miss on frame
//   - bits 0..6: frame_tag in [1..127], 0 = never touched / cleared
// `hit_tick` stores quantized 10ms ticks (wraps cleanly via uint16_t diff up
// to 655 seconds).
struct VoxelCell {
  int8_t log_odds{0};
  uint8_t last_frame{0};
  uint16_t hit_tick{0};
};
static_assert(sizeof(VoxelCell) == 4, "VoxelCell must stay 4 bytes");

// Robocentric 3D sliding voxel map with incrementally maintained 64-bit
// per-column occupancy and free-space bitboards (kept in local Z order so
// bit zi ALWAYS corresponds to world Z = origin_gz_ + zi).
class VoxelBitboardMap {
public:
  void initialize(const TerrainConfig &config);
  void updateConfig(const TerrainConfig &config);
  void reset();

  static inline int wrapCoord(int v, int n) {
    const int r = v % n;
    return r < 0 ? r + n : r;
  }

  inline size_t colIndex(int gx, int gy) const {
    return static_cast<size_t>(wrapCoord(gx, nx_)) * static_cast<size_t>(ny_) +
           static_cast<size_t>(wrapCoord(gy, ny_));
  }

  inline size_t voxelIndex(size_t cidx, int gz) const {
    return cidx * static_cast<size_t>(nz_) +
           static_cast<size_t>(wrapCoord(gz, nz_));
  }

  // Advance frame_tag in [1..127]; clears stale last_frame tags on wrap.
  uint8_t nextFrameTag();

  // Apply one endpoint hit at world voxel (gx, gy, gz). Returns true if this
  // voxel was NOT yet hit in the current frame (so a ray should be cast to it).
  bool markHit(int gx, int gy, int gz, uint8_t frame_tag, uint16_t cur_tick,
               double fraction = -1.0);

  // Apply one free-space miss at precomputed (cidx, local_zi, vidx).
  void applyMiss(size_t cidx, int local_zi, size_t vidx, uint8_t frame_tag);

  // Clear robot self-cylinder occupancy above ground.
  void clearSelfCylinder(double rx, double ry, double rz);

  // Slide the robocentric window; shifts 64-bit bitboards in Z and clears
  // evicted X/Y/Z slices without reallocating.
  void slideWindow(int new_gx, int new_gy, int new_gz);

  // Sparse dt-scaled fading: iterates ONLY occupied bits in col_occ_bits_!
  void applySparseDecay(double r_z, uint16_t cur_tick, double decay_dt);

  // Refresh z_world_lut_ and wz_lut_ after sliding.
  void refreshZLut();

  inline int lMin() const { return std::max(-127, config_.l_min); }

  int nx_{0}, ny_{0}, nz_{0};
  int requested_nz_{0};
  bool nz_clamped_{false};
  int half_nx_{0}, half_ny_{0};
  int origin_gx_{0}, origin_gy_{0}, origin_gz_{0};
  bool window_initialized_{false};
  double resolution_{0.05};
  double inv_resolution_{20.0};
  double resolution_z_{0.05};
  double inv_resolution_z_{20.0};
  uint64_t z_valid_mask_{~uint64_t{0}};
  uint8_t frame_tag_{0};

  // Packed 4-byte 3D voxel grid: indexed by (wx * ny + wy) * nz + wz.
  std::vector<VoxelCell> voxels_;
  // Lower and upper subvoxel bins of this frame’s hits, four bits each.
  std::vector<uint8_t> hit_bounds_;

  // Incrementally maintained 64-bit local-Z column bitboards (~921 KB @ 5cm).
  std::vector<uint64_t> col_occ_bits_;
  std::vector<uint64_t> col_free_bits_;

  // Per-column ring-indexed states.
  std::vector<float> col_active_z_;
  std::vector<uint8_t> obs_confirm_cnt_;
  std::vector<uint8_t> obs_active_;
  std::vector<uint8_t> obs_sem_;
  std::vector<float> obs_z_;
  std::vector<double> drop_until_;
  std::vector<uint8_t> ov_confirm_cnt_;
  std::vector<uint8_t> ov_active_;
  std::vector<float> ov_z_;
  std::vector<double> ov_stamp_;

  std::vector<int> wz_lut_;
  std::vector<double> z_world_lut_;

private:
  TerrainConfig config_;
};

} // namespace core
} // namespace rog_terrain_perception

#endif // ROG_TERRAIN_PERCEPTION__CORE__VOXEL_BITBOARD_MAP_HPP_
