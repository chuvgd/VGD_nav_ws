#ifndef NAV2_ROG_TERRAIN_COSTMAP_PLUGIN__ROG_TERRAIN_LAYER_HPP_
#define NAV2_ROG_TERRAIN_COSTMAP_PLUGIN__ROG_TERRAIN_LAYER_HPP_

#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "nav2_costmap_2d/costmap_layer.hpp"
#include "nav2_costmap_2d/footprint.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"

namespace nav2_rog_terrain_costmap_plugin {

class RogTerrainLayer : public nav2_costmap_2d::CostmapLayer {
public:
  RogTerrainLayer();
  ~RogTerrainLayer() override;

  void onInitialize() override;
  void activate() override;
  void deactivate() override;
  void reset() override;
  void matchSize() override;
  void updateOrigin(double new_origin_x, double new_origin_y) override;
  void clearArea(int start_x, int start_y, int end_x, int end_y,
                 bool invert) override;

  void updateBounds(double robot_x, double robot_y, double robot_yaw,
                    double *min_x, double *min_y, double *max_x,
                    double *max_y) override;

  void updateCosts(nav2_costmap_2d::Costmap2D &master_grid, int min_i,
                   int min_j, int max_i, int max_j) override;

  bool isClearable() override { return true; }

private:
  void gridCallback(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg);
  void clearActiveCells(double *min_x, double *min_y, double *max_x,
                        double *max_y);

  std::string terrain_grid_topic_;
  std::string global_frame_;
  double transform_tolerance_{0.25};
  double max_data_range_{6.0};
  double observation_timeout_{2.0};
  bool footprint_clearing_enabled_{true};

  // Compact list of cell indices currently stamped (!= NO_INFORMATION).
  std::vector<uint32_t> active_indices_;
  std::vector<geometry_msgs::msg::Point> transformed_footprint_;

  // Latest received terrain OccupancyGrid snapshot and last applied snapshot.
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr latest_grid_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr last_applied_grid_;

  // Last grid reception and successful application timestamps (ns) for
  // observation_timeout_ freshness (prevents frozen snapshots under TF skew).
  int64_t last_msg_time_ns_{-1};
  int64_t last_applied_ns_{-1};

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_sub_;
  std::mutex mutex_;
};

} // namespace nav2_rog_terrain_costmap_plugin

#endif // NAV2_ROG_TERRAIN_COSTMAP_PLUGIN__ROG_TERRAIN_LAYER_HPP_
