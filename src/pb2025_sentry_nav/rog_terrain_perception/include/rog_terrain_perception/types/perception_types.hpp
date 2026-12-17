#ifndef ROG_TERRAIN_PERCEPTION__TYPES__PERCEPTION_TYPES_HPP_
#define ROG_TERRAIN_PERCEPTION__TYPES__PERCEPTION_TYPES_HPP_

#include <Eigen/Dense>
#include <cstdint>

namespace rog_terrain_perception {

struct ColInfo {
  bool valid{false};
  bool has_surface{false};
  bool has_body_obs{false};
  bool has_overhead{false};
  // Lightweight component counters (only used for the DEBUG log).
  bool free_overhead_candidate{false};
  bool free_overhead_component{false};
  // Evidence retained by the overhead-memory guards.
  bool body_from_solid{false};
  double ground_z{0.0};
  double wx{0.0};
  double wy{0.0};
  double z_low{0.0};
  double z_surf{0.0};
  float col_last_hit_time{0.0f};
  uint64_t occ_mask{0};
  // occ_mask/known_mask use the local Z window index (bit zi == origin_gz_ +
  // zi).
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

} // namespace rog_terrain_perception

#endif // ROG_TERRAIN_PERCEPTION__TYPES__PERCEPTION_TYPES_HPP_
