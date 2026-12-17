#ifndef ROG_TERRAIN_PERCEPTION__SEMANTICS__OVERHEAD_COMPONENTS_HPP_
#define ROG_TERRAIN_PERCEPTION__SEMANTICS__OVERHEAD_COMPONENTS_HPP_

#include <cstdint>
#include <vector>

#include "rog_terrain_perception/types/perception_types.hpp"

namespace rog_terrain_perception {
namespace semantics {

// Configuration for the 3D free-space overhead component pass.  All decisions
// are made from the occupancy/known masks and the column's P1 BODY point; this
// pass does not use the robot's current altitude or the ground reference.
struct OverheadComponentConfig {
  bool enabled{true};
  int min_component_cells{3};
  double z_tolerance{0.15};
  double clearance_margin{0.05};
  // Derived values supplied by the pipeline.
  double robot_height{0.235};
  double min_clearance{0.10};
  double gap_fill{0.15};
};

struct OverheadComponentContext {
  int nx{0};
  int ny{0};
  int nz{0};
  double resolution{0.05};
  const std::vector<double> *z_world_lut{nullptr};
};

// Promote P1 BODY columns that are actually a high structural component with
// a known-free clearance gap below them.  A wall/step/support has occupancy
// down to the lower surface and therefore has no qualifying gap.  A low body
// below a high structure is preserved by checking the P1 first-BODY point.
void classifyOverheadComponents(const OverheadComponentContext &ctx,
                                const OverheadComponentConfig &cfg,
                                std::vector<ColInfo> &cols);

} // namespace semantics
} // namespace rog_terrain_perception

#endif // ROG_TERRAIN_PERCEPTION__SEMANTICS__OVERHEAD_COMPONENTS_HPP_
