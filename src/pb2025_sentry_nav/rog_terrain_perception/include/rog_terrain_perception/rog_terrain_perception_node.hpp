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
  struct ColInfo {
    bool valid{false};
    bool has_surface{false};
    bool has_body_obs{false};
    bool has_lower_body_obs{false};
    bool has_upper_body_only{false};
    bool has_overhead{false};
    bool ground_backed_overhead{false};
    uint8_t body_occ_cnt{0};
    double wx{0.0};
    double wy{0.0};
    double z_low{0.0};
    double z_surf{0.0};
    float col_last_hit_time{0.0f};
    uint64_t occ_mask{0};
    // Column projection evidence.  occ_mask/known_mask use the local Z window
    // index (bit zi == window slice origin_gz_ + zi).  known_mask contains every
    // voxel with non-zero log-odds (known free or occupied); it is what the
    // vertical-occupancy classifier uses as "observed".
    uint64_t known_mask{0};
    int known_count{0};
    int occ_count{0};
    double z_high{0.0};
    double height_delta{0.0};
    double vertical_occ_ratio{0.0};
    double max_hole{0.0};
    int robot_band_occ{0};
    int robot_band_known{0};
    Eigen::Vector3d first_body_pt{Eigen::Vector3d::Zero()};
    Eigen::Vector3d first_overhead_pt{Eigen::Vector3d::Zero()};
  };

  void cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  void processAndPublish(const rclcpp::Time &stamp, float cur_time_rel,
                         double r_x, double r_y, double r_z);
  void slideWindow(int new_gx, int new_gy, int new_gz);
  void clearVoxel(int gx, int gy, int gz);
  void clearSelfCylinder(double rx, double ry, double rz);
  void castRayDDA(double sx, double sy, double sz, double ex, double ey,
                  double ez, int egx, int egy, int egz, bool has_endpoint_hit,
                  float cur_time_rel);
  void clearDynamicObstaclesAngular(double sx, double sy, double sz, double r_z,
                                    float cur_time_rel);
  inline size_t colIndex(int gx, int gy) const;

  // Parameters
  std::string cloud_topic_;
  std::string odom_frame_;
  std::string sensor_frame_;
  std::string robot_frame_;
  double tf_timeout_{0.1};
  double publish_rate_{25.0};

  double resolution_{0.05};
  double inv_resolution_{20.0};
  double window_size_x_{12.0};
  double window_size_y_{12.0};
  double window_size_z_{3.0};
  double z_lower_margin_{0.80};

  int l_hit_{22};
  int l_miss_{20};
  // Miss evidence for free-space rays cast by the 3D DDA. This is intentionally
  // separate from l_miss_ (used by the 2D angular dynamic-obstacle clearing):
  // static ground/overhead beams must not be erased by a single sparse free ray.
  int l_miss_ray_{20};
  int l_min_{-15};
  int l_max_{45};
  int l_occ_thresh_{20};

  // Split temporal decay (STVL principle): slow for ground, faster for body
  double ground_decay_keep_{6.0};
  double ground_decay_clear_{12.0};
  double body_decay_keep_{0.7};
  double body_decay_clear_{1.3};

  // Angular-bin visibility clearing (CMU terrain_analysis clearDyObs)
  bool enable_angular_clearing_{true};
  double angular_clear_range_{6.0};
  double angular_clear_margin_{0.25};
  double angular_clear_min_age_{0.40};

  double min_clearance_{0.10};
  double robot_height_{0.235};
  double overhead_max_height_{1.20};
  double max_slope_deg_{22.0};
  double step_height_thresh_{0.11};
  double max_drop_height_{0.14};
  double drop_slope_tan_{0.45};
  double drop_lookahead_dist_{0.40};
  double terrain_analysis_max_range_{3.2};
  int min_body_obs_neighbors_{2};
  double max_data_range_{10.0};
  double self_filter_radius_{0.50};
  double self_filter_height_{0.65};
  double semantic_memory_ttl_{25.0};
  bool enable_raycasting_{true};

  // Column-level 2D passability projection (ROG-Map/USTC-style vertical
  // structure).  This is the replacement for relying on free rays/memory to
  // decide whether an overhead beam is a tunnel.  Kept behind a switch for
  // A/B validation before it becomes the default.
  bool enable_column_projection_{false};
  double column_gap_fill_{0.15};
  int column_min_observed_{2};
  double column_surface_height_delta_max_{0.25};
  double column_wall_height_delta_min_{0.50};
  double column_wall_occupancy_ratio_min_{0.80};
  double column_tunnel_occupancy_ratio_max_{0.60};
  double column_semantic_hold_{0.0};  // short wall/overhead hysteresis, not 25 s

  // Ring-buffer dimensions
  int nx_{0}, ny_{0}, nz_{0};
  int half_nx_{0}, half_ny_{0};
  int origin_gx_{0}, origin_gy_{0}, origin_gz_{0};
  bool window_initialized_{false};

  std::vector<int16_t> log_odds_;
  std::vector<uint32_t> last_hit_frame_;
  std::vector<uint32_t> last_miss_frame_;
  std::vector<float> last_hit_time_;
  std::vector<float> last_miss_time_;
  std::vector<uint16_t> col_occ_count_;
  std::vector<uint8_t> obs_confirm_cnt_;
  std::vector<uint8_t> obs_active_;
  std::vector<uint8_t> obs_sem_;
  std::vector<float> obs_z_;
  std::vector<uint8_t> ov_confirm_cnt_;
  std::vector<uint8_t> ov_active_;
  std::vector<float> ov_z_;
  // Persistent per-column semantic memory (0=NONE, 1=WALL, 2=OVERHEAD)
  std::vector<uint8_t> mem_sem_;
  std::vector<float> mem_last_seen_t_;
  uint32_t frame_id_{1};
  bool time_origin_set_{false};
  double time_origin_sec_{0.0};
  bool has_published_{false};
  double last_publish_sec_{0.0};

  // Angular-bin max-range image (1 deg azimuth x 2 deg elevation)
  static constexpr int kAzBins = 360;
  static constexpr int kElBins = 45; // [-30 deg, +60 deg)
  static constexpr double kElMinDeg = -30.0;
  static constexpr double kElStepDeg = 2.0;
  std::vector<float> bin_max_range_;

  // Reusable per-frame scratch buffers (avoid per-tick heap allocations)
  std::vector<int> wz_lut_;
  std::vector<double> z_world_lut_;
  std::vector<ColInfo> cols_;
  std::vector<double> ground_z_;
  std::vector<double> ground_z_smooth_;
  std::vector<uint8_t> ground_valid_;
  std::vector<uint8_t> ground_gap_dist_;
  std::vector<int> bfs_queue_;
  std::vector<uint8_t> float_visited_;
  std::vector<int> float_comp_cells_;
  std::vector<uint8_t> raw_body_obs_;
  std::vector<double> z_smooth_;
  std::vector<uint8_t> z_smooth_valid_;
  std::vector<SemanticType> sem_grid_;
  std::vector<uint8_t> active_obs_grid_;
  std::vector<int8_t> terrain_grid_buf_;
  std::vector<Eigen::Vector3d> ground_pts_buf_;
  std::vector<Eigen::Vector3d> obs_pts_buf_;
  std::vector<Eigen::Vector3d> overhead_pts_buf_;
  std::vector<std::array<float, 4>> debug_pts_buf_;

  // Precomputed 7x7 neighbor distance LUT (dx, dy in [-3, 3], +/-0.15m)
  static constexpr int kSlopeRadius = 3;
  static constexpr int kSlopeSize = 2 * kSlopeRadius + 1;
  std::array<double, kSlopeSize * kSlopeSize> nbr_dist_lut_{};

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
