#ifndef ROG_TERRAIN_PERCEPTION__TYPES__SEMANTIC_TYPES_HPP_
#define ROG_TERRAIN_PERCEPTION__TYPES__SEMANTIC_TYPES_HPP_

#include <cstdint>

namespace rog_terrain_perception
{

enum class SemanticType : uint8_t
{
  UNKNOWN = 0,
  SURFACE = 1,
  BODY_OBSTACLE = 2,
  TUNNEL_OVERHEAD = 3,
  STEEP_SLOPE = 4,
  DROP_OFF = 5
};

}  // namespace rog_terrain_perception

#endif  // ROG_TERRAIN_PERCEPTION__TYPES__SEMANTIC_TYPES_HPP_
