cmake_minimum_required(VERSION 3.8)
project(rog_terrain_perception)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
endif()

add_executable(rog_terrain_perception_node
  src/rog_terrain_perception_node.cpp
  src/semantics/column_features.cpp
  src/semantics/column_classifier.cpp
  src/semantics/overhead_components.cpp
  src/semantics/overhead_memory.cpp
  src/ros/parameter_loader.cpp
  src/pipeline/terrain_pipeline.cpp
  src/core/ground_estimator.cpp
  src/core/ray_visibility.cpp
  src/core/sliding_voxel_map.cpp
  src/semantics/slope_drop.cpp
  src/semantics/temporal_filter.cpp
  src/semantics/terrain_projection.cpp
)

target_include_directories(rog_terrain_perception_node
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${EIGEN3_INCLUDE_DIRS}
)

target_compile_features(rog_terrain_perception_node PUBLIC cxx_std_17)

ament_target_dependencies(rog_terrain_perception_node
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

install(
  TARGETS rog_terrain_perception_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_terrain_core.cpp")
  ament_add_gtest(test_terrain_core test/test_terrain_core.cpp)
  if(TARGET test_terrain_core)
    target_sources(test_terrain_core PRIVATE
      src/core/sliding_voxel_map.cpp
      src/core/ground_estimator.cpp
      src/core/ray_visibility.cpp
      src/pipeline/terrain_pipeline.cpp
      src/semantics/column_features.cpp
      src/semantics/column_classifier.cpp
      src/semantics/overhead_components.cpp
      src/semantics/overhead_memory.cpp
      src/semantics/slope_drop.cpp
      src/semantics/temporal_filter.cpp
      src/semantics/terrain_projection.cpp
    )
    target_include_directories(test_terrain_core PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include
      ${EIGEN3_INCLUDE_DIRS}
    )
    target_compile_features(test_terrain_core PRIVATE cxx_std_17)
  endif()
endif()

ament_package()
