#ifndef ROG_TERRAIN_PERCEPTION__ROG_TERRAIN_PERCEPTION_NODE_HPP_
#define ROG_TERRAIN_PERCEPTION__ROG_TERRAIN_PERCEPTION_NODE_HPP_

#include <Eigen/Dense>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace rog_terrain_perception {

enum class SemanticType : uint8_t {
  UNKNOWN = 0,
  SURFACE = 1,
  BODY_OBSTACLE = 2,
  TUNNEL_OVERHEAD = 3,
  STEEP_SLOPE = 4,
  DROP_OFF = 5
};

class RogTerrainPerceptionNode : public rclcpp::Node {
public:
  explicit RogTerrainPerceptionNode(
      const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

private:
  void cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  void processAndPublish();
  void slideWindow(int new_gx, int new_gy, int new_gz);
  void clearVoxel(int gx, int gy, int gz);
  inline size_t ringIndex(int gx, int gy, int gz) const;

  // Parameters
  std::string cloud_topic_;
  std::string odom_frame_;
  std::string sensor_frame_;
  std::string robot_frame_;
  double tf_timeout_{0.1};
  double publish_rate_{10.0};

  double resolution_{0.05};
  double window_size_x_{12.0};
  double window_size_y_{12.0};
  double window_size_z_{2.5};

  int l_hit_{25};
  int l_miss_{8};
  int l_min_{-80};
  int l_max_{150};
  int l_occ_thresh_{20};

  double min_clearance_{0.08};
  double robot_height_{0.235};
  double overhead_max_height_{0.80};
  double max_slope_deg_{18.5};
  double max_drop_height_{0.14};
  double drop_slope_tan_{0.445};
  double max_data_range_{10.0};
  bool enable_raycasting_{true};

  // Ring-buffer dimensions
  int nx_{0}, ny_{0}, nz_{0};
  int half_nx_{0}, half_ny_{0};
  int origin_gx_{0}, origin_gy_{0}, origin_gz_{0};
  bool window_initialized_{false};

  std::vector<int16_t> log_odds_;
  std::vector<uint32_t> last_hit_frame_;
  std::vector<uint32_t> last_miss_frame_;
  uint32_t frame_id_{1};

  // ROS / TF
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ground_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr obstacle_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr overhead_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr layer_type_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::mutex mutex_;
  bool has_new_cloud_{false};
};

} // namespace rog_terrain_perception

#endif // ROG_TERRAIN_PERCEPTION__ROG_TERRAIN_PERCEPTION_NODE_HPP_
