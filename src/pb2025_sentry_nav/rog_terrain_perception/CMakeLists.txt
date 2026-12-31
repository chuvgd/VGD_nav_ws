cmake_minimum_required(VERSION 3.8)
project(rog_terrain_perception)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(TBB QUIET)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
endif()

# V3 ROS-independent core library (4-byte Bitboard Map + Multi-Layer 3D BFS).
add_library(rog_terrain_core STATIC
  src/core/voxel_bitboard_map.cpp
  src/core/ray_caster.cpp
  src/pipeline/terrain_pipeline.cpp
  src/pipeline/structure_memory.cpp
  src/semantics/column_features.cpp
  src/semantics/multi_layer_traversability.cpp
  src/semantics/slope_drop.cpp
  src/semantics/temporal_filter.cpp
  src/semantics/terrain_projection.cpp
)

set_target_properties(rog_terrain_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

target_include_directories(rog_terrain_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${EIGEN3_INCLUDE_DIRS}
)

target_compile_features(rog_terrain_core PUBLIC cxx_std_17)
target_compile_options(rog_terrain_core PRIVATE -Wall -Wextra -Wpedantic)

if(TBB_FOUND)
  target_compile_definitions(rog_terrain_core PRIVATE ROG_TERRAIN_USE_TBB)
  target_link_libraries(rog_terrain_core PUBLIC TBB::tbb)
endif()

# Composable ROS2 node library + auto-generated standalone executable
# `rog_terrain_perception_node` (runs in nav2_container when use_composition:=True
# or standalone when use_composition:=False / ros2 run).
add_library(rog_terrain_perception_component SHARED
  src/rog_terrain_perception_node.cpp
  src/ros/parameter_loader.cpp
)

target_link_libraries(rog_terrain_perception_component rog_terrain_core)
target_compile_features(rog_terrain_perception_component PUBLIC cxx_std_17)
target_compile_options(rog_terrain_perception_component PRIVATE -Wall -Wextra -Wpedantic)

ament_target_dependencies(rog_terrain_perception_component
  rclcpp
  rclcpp_components
  rcl_interfaces
  sensor_msgs
  nav_msgs
  geometry_msgs
  tf2
  tf2_ros
)

rclcpp_components_register_node(rog_terrain_perception_component
  PLUGIN "rog_terrain_perception::RogTerrainPerceptionNode"
  EXECUTABLE rog_terrain_perception_node
)

install(
  TARGETS rog_terrain_perception_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
  OPTIONAL
)

install(
  DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/checks/structure_memory.cpp")
  ament_add_gtest(test_structure_memory checks/structure_memory.cpp)
  target_link_libraries(test_structure_memory rog_terrain_core)
endif()

if(BUILD_TESTING AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/regression/terrain_memory.cpp")
  ament_add_gtest(test_terrain_memory regression/terrain_memory.cpp)
  target_link_libraries(test_terrain_memory rog_terrain_core)
endif()

foreach(test_name IN ITEMS test_voxel_time test_ground_gap test_semantic_evidence)
  if(BUILD_TESTING AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tests/${test_name}.cpp")
    ament_add_gtest(${test_name} tests/${test_name}.cpp)
    target_link_libraries(${test_name} rog_terrain_core)
  endif()
endforeach()

if(BUILD_TESTING AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_terrain_core.cpp")
  ament_add_gtest(test_terrain_core test/test_terrain_core.cpp)
  if(TARGET test_terrain_core)
    target_link_libraries(test_terrain_core rog_terrain_core)
    target_compile_features(test_terrain_core PRIVATE cxx_std_17)
    target_compile_options(test_terrain_core PRIVATE -Wall -Wextra -Wpedantic)
  endif()
endif()

ament_package()
