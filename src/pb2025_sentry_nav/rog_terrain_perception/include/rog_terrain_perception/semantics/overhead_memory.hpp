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
};

struct OverheadMemoryContext {
  int nx{0};
  int ny{0};
  int nz{0};
  int origin_gx{0};
  int origin_gy{0};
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
class OverheadMemory {
public:
  void apply(const OverheadMemoryContext &ctx, const OverheadMemoryConfig &cfg,
             std::vector<ColInfo> &cols);

  void clear() { records_.clear(); }

private:
  struct Record {
    uint64_t high_mask{0};
    double bottom{0.0};
    double z_high{0.0};
    int views{0};
    double last_seen{0.0};
  };
  std::unordered_map<uint64_t, Record> records_;
  double last_prune_{0.0};
};

} // namespace semantics
} // namespace rog_terrain_perception

#endif // ROG_TERRAIN_PERCEPTION__SEMANTICS__OVERHEAD_MEMORY_HPP_
