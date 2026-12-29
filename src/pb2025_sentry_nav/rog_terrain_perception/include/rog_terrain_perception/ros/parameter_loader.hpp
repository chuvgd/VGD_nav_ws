#ifndef ROG_TERRAIN_PERCEPTION__ROS__PARAMETER_LOADER_HPP_
#define ROG_TERRAIN_PERCEPTION__ROS__PARAMETER_LOADER_HPP_

#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rog_terrain_perception/config/terrain_config.hpp"

namespace rog_terrain_perception {

// Declare/read/validate all ROS2 parameters and return a runtime snapshot.
TerrainConfig loadTerrainConfig(rclcpp::Node &node);

// Apply dynamic `ros2 param set` updates to non-structural runtime parameters.
// Rejects structural geometry changes (resolution/window_size) cleanly.
bool applyRuntimeParameterUpdates(const std::vector<rclcpp::Parameter> &params,
                                  TerrainConfig &cfg,
                                  std::string &reject_reason);

} // namespace rog_terrain_perception

#endif // ROG_TERRAIN_PERCEPTION__ROS__PARAMETER_LOADER_HPP_
