#ifndef ROG_TERRAIN_PERCEPTION__ROS__PARAMETER_LOADER_HPP_
#define ROG_TERRAIN_PERCEPTION__ROS__PARAMETER_LOADER_HPP_

#include "rclcpp/rclcpp.hpp"
#include "rog_terrain_perception/config/terrain_config.hpp"

namespace rog_terrain_perception
{

// Declare/read all ROS2 parameters and return an immutable-in-use snapshot.
// YAML and `ros2 param` remain the configuration interface.
TerrainConfig loadTerrainConfig(rclcpp::Node & node);

}  // namespace rog_terrain_perception

#endif  // ROG_TERRAIN_PERCEPTION__ROS__PARAMETER_LOADER_HPP_
