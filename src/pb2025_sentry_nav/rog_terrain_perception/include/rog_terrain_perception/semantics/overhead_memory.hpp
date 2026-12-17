#ifndef ROG_TERRAIN_PERCEPTION__SEMANTICS__OVERHEAD_MEMORY_HPP_
#define ROG_TERRAIN_PERCEPTION__SEMANTICS__OVERHEAD_MEMORY_HPP_

#include <cstdint>
#include <unordered_map>
#include <vector>

#include "rog_terrain_perception/types/perception_types.hpp"

namespace rog_terrain_perception {
namespace semantics {

struct OverheadMemoryConfig {
  bool enabled{true};
  int min_views{2};
  int min_component_cells{3};
  double z_tolerance{0.15};
  double lifetime_sec{300.0};
  // Do not overwrite a ramp/steep surface with a remembered overhead when
  // the local ground gradient already reaches the STEEP threshold.
  bool use_slope_guard{false};
  double max_surface_slope{0.41};
};

struct OverheadMemoryContext {
  int nx{0};
  int ny{0};
  int nz{0};
  int origin_gx{0};
  int origin_gy{0};
  // World Z index of local voxel bit 0.  The 3 m sliding window moves in Z
  // with the robot, so stored signatures must not be kept in window bits.
  int origin_gz{0};
  double resolution{0.05};
  double stamp_sec{0.0};
  const std::vector<double> *z_world_lut{nullptr};
};

// Multi-view semantic memory for overhead structures.  A column that P1 marks
// as overhead in at least min_views distinct frames is remembered by its high
// voxel signature.  If the same high structure later becomes a P1 BODY only
// because the ground/robot reference changed (for example while climbing a
// highland or looking down at a lower tunnel), the memory keeps it overhead.
// A newly observed low obstacle below the remembered high structure is not
// erased.
//
// A world XY column can contain several independent layers (for example a
// highland surface, a beam at ~0.7 m and an upper structure at ~1.3 m).
// Therefore each XY keeps a small list of layered records and voxel signatures
// are stored as world Z indices instead of window-relative bits.
class OverheadMemory {
public:
  void apply(const OverheadMemoryContext &ctx, const OverheadMemoryConfig &cfg,
             std::vector<ColInfo> &cols);

  void clear() {
    records_.clear();
    last_prune_ = 0.0;
  }

private:
  struct Record {
    // Sorted world grid-Z indices of the occupied voxels at/above bottom.
    std::vector<int> z_voxels;
    double bottom{0.0};
    double z_high{0.0};
    int views{0};
    double last_seen{0.0};
  };
  std::unordered_map<uint64_t, std::vector<Record>> records_;
  double last_prune_{0.0};
};

} // namespace semantics
} // namespace rog_terrain_perception

#endif // ROG_TERRAIN_PERCEPTION__SEMANTICS__OVERHEAD_MEMORY_HPP_
