#ifndef ROG_TERRAIN_PERCEPTION__TYPES__SEMANTIC_TYPES_HPP_
#define ROG_TERRAIN_PERCEPTION__TYPES__SEMANTIC_TYPES_HPP_

#include <cstdint>

namespace rog_terrain_perception {

enum class SemanticType : uint8_t {
  UNKNOWN = 0,
  SURFACE = 1,
  BODY_OBSTACLE = 2,
  TUNNEL_OVERHEAD = 3,
  STEEP_SLOPE = 4,
  DROP_OFF = 5
};

// One resolved XY cell. z uses the same metric height as the corresponding
// legacy cloud, not the colour overlay offset. z_min/max are occupied voxel
// centres before closing, not evidence of clearance by themselves.
struct SemanticPoint {
  float x, y, z, ground_z, z_min, z_max, occupancy;
  uint8_t label;
  int8_t cost;
  uint8_t occupied_bins;
  uint8_t flags;
  enum Flag : uint8_t {
    MeasuredGround = 1,
    FreshColumn = 2,
    RayGap = 4,
    Recalled = 8
  };
};
static_assert(sizeof(SemanticPoint) == 32, "PointCloud2 layout");

} // namespace rog_terrain_perception

#endif // ROG_TERRAIN_PERCEPTION__TYPES__SEMANTIC_TYPES_HPP_
