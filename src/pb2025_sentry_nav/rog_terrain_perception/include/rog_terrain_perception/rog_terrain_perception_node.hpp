#ifndef ROG_TERRAIN_PERCEPTION__ROG_TERRAIN_PERCEPTION_NODE_HPP_
#define ROG_TERRAIN_PERCEPTION__ROG_TERRAIN_PERCEPTION_NODE_HPP_

#include <memory>
#include <mutex>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rog_terrain_perception/config/terrain_config.hpp"
#include "rog_terrain_perception/pipeline/terrain_pipeline.hpp"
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
  void publishOutput(const rclcpp::Time &stamp, double r_z, bool pub_debug,
                     bool pub_ground, bool pub_overhead,
                     pipeline::TerrainPipelineOutput &out);
  rcl_interfaces::msg::SetParametersResult
  onParametersSet(const std::vector<rclcpp::Parameter> &params);

  TerrainConfig config_;
  pipeline::TerrainPipeline pipeline_;
  pipeline::TerrainPipelineInput pipeline_input_;
  pipeline::TerrainPipelineOutput pipeline_output_;

  // ROS / TF
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr terrain_grid_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ground_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr obstacle_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr overhead_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr layer_type_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr semantic_pub_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
      param_cb_handle_;

  std::mutex mutex_;
};

} // namespace rog_terrain_perception

#endif // ROG_TERRAIN_PERCEPTION__ROG_TERRAIN_PERCEPTION_NODE_HPP_
