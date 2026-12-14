#ifndef NAV2_ROG_TERRAIN_COSTMAP_PLUGIN__ROG_TERRAIN_LAYER_HPP_
#define NAV2_ROG_TERRAIN_COSTMAP_PLUGIN__ROG_TERRAIN_LAYER_HPP_

#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "nav2_costmap_2d/costmap_layer.hpp"
#include "nav2_costmap_2d/footprint.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace nav2_rog_terrain_costmap_plugin {

using WorldKey = uint64_t;

class RogTerrainLayer : public nav2_costmap_2d::CostmapLayer {
public:
  RogTerrainLayer();
  ~RogTerrainLayer() override;

  void onInitialize() override;
  void activate() override;
  void deactivate() override;
  void reset() override;

  void updateBounds(double robot_x, double robot_y, double robot_yaw,
                    double *min_x, double *min_y, double *max_x,
                    double *max_y) override;

  void updateCosts(nav2_costmap_2d::Costmap2D &master_grid, int min_i,
                   int min_j, int max_i, int max_j) override;

  bool isClearable() override { return true; }

private:
  struct CellState {
    float ground_score{0.0f};
    float obstacle_score{0.0f};
    float overhead_score{0.0f};
    uint8_t computed_cost{0};
    bool is_overhead_free{false};
  };

  void groundCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  void
  obstacleCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  void
  overheadCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  void ingestCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg,
                   int kind); // 0=ground, 1=obstacle, 2=overhead

  std::string ground_topic_;
  std::string obstacle_topic_;
  std::string overhead_topic_;
  std::string global_frame_;
  double tf_timeout_{0.1};

  double max_data_range_{12.0};
  float hit_inc_{5.0f};
  float decay_rate_{0.75f};
  float occ_thresh_{3.0f};
  float max_score_{20.0f};
  bool footprint_clearing_enabled_{true};

  std::unordered_map<WorldKey, CellState> cells_;
  std::vector<geometry_msgs::msg::Point> transformed_footprint_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr ground_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr obstacle_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr overhead_sub_;

  std::mutex mutex_;
  bool has_new_data_{false};
};

} // namespace nav2_rog_terrain_costmap_plugin

#endif // NAV2_ROG_TERRAIN_COSTMAP_PLUGIN__ROG_TERRAIN_LAYER_HPP_
