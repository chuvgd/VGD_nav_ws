#ifndef ROG_TERRAIN_PERCEPTION__TYPES__LAYER_TYPES_HPP_
#define ROG_TERRAIN_PERCEPTION__TYPES__LAYER_TYPES_HPP_

#include <array>
#include <cstdint>
#include <limits>

namespace rog_terrain_perception {

// Maximum distinct vertical solid runs tracked per (x, y) column.
// In a <=3.2m vertical window with robot height >= 0.20m, 4 stacked decks cover
// every practical RoboMaster / indoor multi-level geometry.
constexpr int kMaxColumnLayers = 4;

struct VerticalLayer {
  uint8_t lo_zi{0};
  uint8_t hi_zi{0};
  bool has_ceiling{false};
  bool passable_headroom{false};
  float z_bot{0.0f};
  float z_top{0.0f};
  float headroom{0.0f};
  float ceiling_z{std::numeric_limits<float>::quiet_NaN()};
};

struct ColumnLayers {
  uint8_t count{0};
  // Measured bins only. Closing must never manufacture hit evidence.
  bool has_sparse_gap{false};
  uint8_t supported_bases{
      0}; // Bit k: adjacent measured hits at layer k's base.
  uint64_t occ_closed{0};
  uint64_t free_bits{0};
  std::array<VerticalLayer, kMaxColumnLayers> layers{};
};

// Resolved 2D projection state for each (ix, iy) window cell after 3D
// multi-layer traversability flood-fill.  Compact 24-byte POD layout for
// fast zero-fill and high L1/L2 cache utilization.
struct ActiveColumn {
  // Only for drop comparisons. Never seed BFS from an unreachable layer.
  float observed_z{0};
  float surface_z{0.0f};
  float body_z{0.0f};
  float overhead_z{0.0f};
  uint8_t valid{0};
  uint8_t reached{0};
  uint8_t from_real_layer{0};
  uint8_t has_surface{0};
  enum BodyEvidence : uint8_t {
    NoBody = 0,
    SupportedBody = 1,
    CachedBody = 2,
    DenseBody = 3
  };
  uint8_t has_body_obs{0};
  uint8_t has_overhead{0};
  uint8_t slope_cost{0}; // Soft traversal cost 0..99 (0 = flat/none)
  ActiveColumn() : observed(false), recalled_lip(false), recalled_beam(false) {}
  bool observed : 1;
  bool recalled_lip : 1; // Projection only. body_z stores its marker height.
  bool recalled_beam : 1;
};

// Microsecond stage timing snapshot for online diagnostics and offline bench.
struct PipelineTimings {
  double pass1_hits_us{0.0};
  double pass2_raycast_us{0.0};
  double decay_us{0.0};
  double layer_extract_us{0.0};
  double bfs_traversability_us{0.0};
  double slope_drop_us{0.0};
  double temporal_project_us{0.0};
  double total_us{0.0};
  size_t ray_count{0};
  size_t occupied_columns{0};
};

} // namespace rog_terrain_perception

#endif // ROG_TERRAIN_PERCEPTION__TYPES__LAYER_TYPES_HPP_
