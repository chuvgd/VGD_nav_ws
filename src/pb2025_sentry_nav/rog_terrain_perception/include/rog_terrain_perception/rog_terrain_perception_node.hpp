#ifndef ROG_TERRAIN_PERCEPTION__ROG_TERRAIN_PERCEPTION_NODE_HPP_
#define ROG_TERRAIN_PERCEPTION__ROG_TERRAIN_PERCEPTION_NODE_HPP_

#include <Eigen/Dense>
#include <array>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rog_terrain_perception/config/terrain_config.hpp"
#include "rog_terrain_perception/pipeline/terrain_pipeline.hpp"
#include "rog_terrain_perception/types/perception_types.hpp"
#include "rog_terrain_perception/types/semantic_types.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace rog_terrain_perception {

class RogTerrainPerceptionNode : public rclcpp::Node {
public:
  explicit RogTerrainPerceptionNode(
      const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

private:
  void cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  void publishOutput(const rclcpp::Time &stamp,
                     const pipeline::TerrainPipelineOutput &out);
  // Runtime parameter snapshot; populated from ROS2/YAML by parameter_loader.
  TerrainConfig config_;

  pipeline::TerrainPipeline pipeline_;

  // Latest snapshot produced by a semantic update.  Publishing is a separate
  // consumer of this snapshot and is never allowed to drive semantic timing.
  // Future in-process consumers (for example an ESDF updater) should attach
  // here and consume the same semantic-update timestamp.
  pipeline::TerrainPipelineOutput latest_semantic_output_;
  rclcpp::Time latest_semantic_stamp_;
  bool has_semantic_snapshot_{false};
  bool semantic_pending_publish_{false};
  bool has_published_{false};
  double last_publish_sec_{0.0};

  // ROS / TF
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr terrain_grid_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ground_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr obstacle_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr overhead_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr layer_type_pub_;

  std::mutex mutex_;
};

} // namespace rog_terrain_perception

#endif // ROG_TERRAIN_PERCEPTION__ROG_TERRAIN_PERCEPTION_NODE_HPP_
