#include "rog_terrain_perception/pipeline/terrain_pipeline.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "rog_terrain_perception/core/ground_estimator.hpp"
#include "rog_terrain_perception/core/ray_visibility.hpp"
#include "rog_terrain_perception/semantics/column_classifier.hpp"
#include "rog_terrain_perception/semantics/overhead_components.hpp"
#include "rog_terrain_perception/semantics/overhead_memory.hpp"
#include "rog_terrain_perception/semantics/slope_drop.hpp"
#include "rog_terrain_perception/semantics/temporal_filter.hpp"
#include "rog_terrain_perception/semantics/terrain_projection.hpp"

namespace rog_terrain_perception {
namespace pipeline {

namespace {
inline int wrapCoord(int v, int n) {
  const int r = v % n;
  return r < 0 ? r + n : r;
}
} // namespace

void TerrainPipeline::initialize(const TerrainConfig &config) {
  config_ = config;
  map_.initialize(config_);
  const size_t total_cols =
      static_cast<size_t>(map_.nx_) * static_cast<size_t>(map_.ny_);

  bin_max_range_.assign(static_cast<size_t>(kAzBins * kElBins), 0.0f);
  ground_z_.assign(total_cols, 0.0);
  ground_z_smooth_.assign(total_cols, 0.0);
  ground_valid_.assign(total_cols, 0);
  ground_gap_dist_.assign(total_cols, 255);
  bfs_queue_.reserve(total_cols);
  float_visited_.assign(total_cols, 0);
  float_comp_cells_.reserve(1024);
  raw_body_obs_.assign(total_cols, 0);
  z_smooth_.assign(total_cols, 0.0);
  z_smooth_valid_.assign(total_cols, 0);
  sem_grid_.assign(total_cols, SemanticType::UNKNOWN);
  active_obs_grid_.assign(total_cols, 0);
  terrain_grid_buf_.assign(total_cols, -1);
  ground_pts_buf_.reserve(8192);
  obs_pts_buf_.reserve(4096);
  overhead_pts_buf_.reserve(1024);
  debug_pts_buf_.reserve(8192);

  for (int dx = -kSlopeRadius; dx <= kSlopeRadius; ++dx) {
    for (int dy = -kSlopeRadius; dy <= kSlopeRadius; ++dy) {
      const int idx = (dx + kSlopeRadius) * kSlopeSize + (dy + kSlopeRadius);
      nbr_dist_lut_[static_cast<size_t>(idx)] =
          std::hypot(static_cast<double>(dx), static_cast<double>(dy)) *
          map_.resolution_;
    }
  }
  time_origin_set_ = false;
  time_origin_sec_ = 0.0;
  has_semantic_ = false;
  last_semantic_sec_ = 0.0;
}

bool TerrainPipeline::processCloud(const TerrainPipelineInput &input,
                                   TerrainPipelineOutput &output) {
  auto &nx_ = map_.nx_;
  auto &ny_ = map_.ny_;
  auto &nz_ = map_.nz_;
  auto &half_nx_ = map_.half_nx_;
  auto &half_ny_ = map_.half_ny_;
  auto &origin_gx_ = map_.origin_gx_;
  auto &origin_gy_ = map_.origin_gy_;
  auto &origin_gz_ = map_.origin_gz_;
  auto &window_initialized_ = map_.window_initialized_;
  auto &resolution_ = map_.resolution_;
  auto &inv_resolution_ = map_.inv_resolution_;
  auto &frame_id_ = map_.frame_id_;
  auto &log_odds_ = map_.log_odds_;
  auto &last_hit_frame_ = map_.last_hit_frame_;
  auto &last_miss_frame_ = map_.last_miss_frame_;
  auto &last_hit_time_ = map_.last_hit_time_;
  auto &last_miss_time_ = map_.last_miss_time_;
  auto &col_occ_count_ = map_.col_occ_count_;
  auto &obs_confirm_cnt_ = map_.obs_confirm_cnt_;
  auto &obs_active_ = map_.obs_active_;
  auto &obs_sem_ = map_.obs_sem_;
  auto &obs_z_ = map_.obs_z_;
  auto &ov_confirm_cnt_ = map_.ov_confirm_cnt_;
  auto &ov_active_ = map_.ov_active_;
  auto &ov_z_ = map_.ov_z_;
  auto &wz_lut_ = map_.wz_lut_;
  auto &z_world_lut_ = map_.z_world_lut_;
  auto &cols_ = map_.cols_;

  output.valid = false;
  if (!time_origin_set_) {
    time_origin_sec_ = input.stamp_sec;
    time_origin_set_ = true;
  }
  const float cur_time_rel =
      static_cast<float>(input.stamp_sec - time_origin_sec_);
  const double r_x = input.rx;
  const double r_y = input.ry;
  const double r_z = input.rz;
  const double sx = input.sx;
  const double sy = input.sy;
  const double sz = input.sz;

  const int new_ox =
      static_cast<int>(std::floor(r_x * inv_resolution_)) - half_nx_;
  const int new_oy =
      static_cast<int>(std::floor(r_y * inv_resolution_)) - half_ny_;
  const int new_oz = static_cast<int>(
      std::floor((r_z - config_.z_lower_margin) * inv_resolution_));
  map_.slideWindow(new_ox, new_oy, new_oz);
  map_.clearSelfCylinder(r_x, r_y, r_z);

  frame_id_++;
  if (frame_id_ == 0) {
    std::fill(last_hit_frame_.begin(), last_hit_frame_.end(), 0);
    std::fill(last_miss_frame_.begin(), last_miss_frame_.end(), 0);
    frame_id_ = 1;
  }
  if (config_.enable_angular_clearing && input.have_sensor_origin) {
    std::fill(bin_max_range_.begin(), bin_max_range_.end(), 0.0f);
  }

  core::RayVisibilityConfig ray_cfg;
  ray_cfg.l_miss = config_.l_miss;
  ray_cfg.l_miss_ray = config_.l_miss_ray;
  ray_cfg.l_min = config_.l_min;
  ray_cfg.l_occ_thresh = config_.l_occ_thresh;
  ray_cfg.min_clearance = config_.min_clearance;
  ray_cfg.angular_clear_range = config_.angular_clear_range;
  ray_cfg.angular_clear_margin = config_.angular_clear_margin;
  ray_cfg.angular_clear_min_age = config_.angular_clear_min_age;
  core::RayVisibilityContext ray_ctx;
  ray_ctx.nx = nx_;
  ray_ctx.ny = ny_;
  ray_ctx.nz = nz_;
  ray_ctx.origin_gx = origin_gx_;
  ray_ctx.origin_gy = origin_gy_;
  ray_ctx.origin_gz = origin_gz_;
  ray_ctx.resolution = resolution_;
  ray_ctx.inv_resolution = inv_resolution_;
  ray_ctx.frame_id = frame_id_;
  ray_ctx.log_odds = &log_odds_;
  ray_ctx.last_hit_frame = &last_hit_frame_;
  ray_ctx.last_miss_frame = &last_miss_frame_;
  ray_ctx.last_hit_time = &last_hit_time_;
  ray_ctx.last_miss_time = &last_miss_time_;
  ray_ctx.col_occ_count = &col_occ_count_;
  ray_ctx.wz_lut = &wz_lut_;
  ray_ctx.z_world_lut = &z_world_lut_;
  ray_ctx.bin_max_range = &bin_max_range_;

  const double max_range_sq = config_.max_data_range * config_.max_data_range;
  const double self_radius_sq =
      config_.self_filter_radius * config_.self_filter_radius;

  for (const auto &pt : input.points_odom) {
    const double px = pt.x();
    const double py = pt.y();
    const double pz = pt.z();
    if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz)) {
      continue;
    }
    const double rdx = px - r_x;
    const double rdy = py - r_y;
    const double rdz = pz - r_z;
    if (rdx * rdx + rdy * rdy < self_radius_sq && rdz >= -0.25 &&
        rdz <= config_.self_filter_height) {
      continue;
    }
    const double dx = px - sx;
    const double dy = py - sy;
    const double dz = pz - sz;
    const double dist_sq = dx * dx + dy * dy + dz * dz;
    if (dist_sq < 0.04) {
      continue;
    }
    const double dist = std::sqrt(dist_sq);
    if (config_.enable_angular_clearing && input.have_sensor_origin) {
      int az_bin = 0, el_bin = 0;
      if (core::computeAngularBin(dx, dy, dz, dist, kAzBins, kElBins, kElMinDeg,
                                  kElStepDeg, az_bin, el_bin)) {
        float &bin_r =
            bin_max_range_[static_cast<size_t>(el_bin * kAzBins + az_bin)];
        const float clamped_r =
            static_cast<float>(std::min(dist, config_.max_data_range));
        if (clamped_r > bin_r) {
          bin_r = clamped_r;
        }
      }
    }
    bool mark_hit = true;
    double ex = px, ey = py, ez = pz;
    if (dist_sq > max_range_sq) {
      mark_hit = false;
      const double scale = config_.max_data_range / dist;
      ex = sx + dx * scale;
      ey = sy + dy * scale;
      ez = sz + dz * scale;
    }
    const int egx = static_cast<int>(std::floor(ex * inv_resolution_));
    const int egy = static_cast<int>(std::floor(ey * inv_resolution_));
    const int egz = static_cast<int>(std::floor(ez * inv_resolution_));
    bool has_in_grid_hit = false;
    bool already_cast_to_endpoint = false;
    if (mark_hit && egx >= origin_gx_ && egx < origin_gx_ + nx_ &&
        egy >= origin_gy_ && egy < origin_gy_ + ny_ && egz >= origin_gz_ &&
        egz < origin_gz_ + nz_) {
      has_in_grid_hit = true;
      const size_t cidx = map_.colIndex(egx, egy);
      const size_t eidx = cidx * static_cast<size_t>(nz_) +
                          static_cast<size_t>(wrapCoord(egz, nz_));
      if (last_hit_frame_[eidx] == frame_id_) {
        already_cast_to_endpoint = true;
      } else {
        last_hit_frame_[eidx] = frame_id_;
        last_hit_time_[eidx] = cur_time_rel;
        const int16_t prev = log_odds_[eidx];
        const int16_t next = static_cast<int16_t>(std::min<int>(
            config_.l_max, static_cast<int>(prev) + config_.l_hit));
        log_odds_[eidx] = next;
        if (prev < config_.l_occ_thresh && next >= config_.l_occ_thresh) {
          col_occ_count_[cidx]++;
        }
      }
    }
    if (config_.enable_raycasting && input.have_sensor_origin &&
        !already_cast_to_endpoint) {
      core::castRayDDA(ray_ctx, ray_cfg, sx, sy, sz, ex, ey, ez, egx, egy, egz,
                       has_in_grid_hit, cur_time_rel);
    }
  }
  if (config_.enable_angular_clearing && input.have_sensor_origin) {
    core::clearDynamicObstaclesAngular(ray_ctx, ray_cfg, sx, sy, sz, r_z,
                                       cur_time_rel);
  }

  // The map/raycast above always follows the incoming cloud.  Semantic
  // processing below is rate-limited independently of publishing.
  const double min_semantic_dt = 1.0 / std::max(1.0, config_.semantic_rate);
  if (!has_semantic_ ||
      (input.stamp_sec - last_semantic_sec_) >= min_semantic_dt - 1e-3 ||
      input.stamp_sec < last_semantic_sec_) {
    has_semantic_ = true;
    last_semantic_sec_ = input.stamp_sec;
  } else {
    return false;
  }

  if (!window_initialized_) {
    return false;
  }
  const bool pub_debug = input.pub_debug;
  const bool pub_ground = input.pub_ground;
  const bool pub_overhead = input.pub_overhead;
  const double grid_origin_x = static_cast<double>(origin_gx_) * resolution_;
  const double grid_origin_y = static_cast<double>(origin_gy_) * resolution_;

  const float g_keep_t =
      static_cast<float>(std::max(0.0, config_.ground_decay_keep));
  const float g_clear_t =
      static_cast<float>(std::max(0.0, config_.ground_decay_clear));
  const float b_keep_t =
      static_cast<float>(std::max(0.0, config_.body_decay_keep));
  const float b_clear_t =
      static_cast<float>(std::max(0.0, config_.body_decay_clear));

  for (int i = 0; i < nz_; ++i) {
    const int gz = origin_gz_ + i;
    wz_lut_[static_cast<size_t>(i)] = wrapCoord(gz, nz_);
    z_world_lut_[static_cast<size_t>(i)] =
        (static_cast<double>(gz) + 0.5) * resolution_;
  }

  const size_t ny_sz = static_cast<size_t>(ny_);
  const size_t nz_sz = static_cast<size_t>(nz_);
  const size_t total_cols = static_cast<size_t>(nx_) * ny_sz;

  // Every per-column field (including the first-body/overhead points) is
  // per-frame evidence.  Resetting the whole struct prevents a previous
  // frame's BODY/overhead point from leaking into this frame when the column
  // is not reclassified.
  for (size_t i = 0; i < total_cols; ++i) {
    cols_[i] = ColInfo{};
  }

  // Stage 1: Split temporal decay (ground slow, elevated body faster) +
  // build compact 64-bit vertical occupancy mask per column.
  for (int ix = 0; ix < nx_; ++ix) {
    const int gx = origin_gx_ + ix;
    const int wx_idx = wrapCoord(gx, nx_);
    const double wx = (static_cast<double>(gx) + 0.5) * resolution_;
    const size_t row_off = static_cast<size_t>(ix) * ny_sz;

    for (int iy = 0; iy < ny_; ++iy) {
      const int gy = origin_gy_ + iy;
      const int wy_idx = wrapCoord(gy, ny_);
      const size_t cidx =
          static_cast<size_t>(wx_idx) * ny_sz + static_cast<size_t>(wy_idx);
      if (col_occ_count_[cidx] == 0) {
        continue;
      }

      const size_t base_idx = cidx * nz_sz;
      int first_zi = -1;
      double first_z = 0.0;
      uint64_t mask = 0;
      uint64_t known_mask = 0;
      float max_hit_t = 0.0f;

      for (int zi = 0; zi < nz_; ++zi) {
        const size_t vidx =
            base_idx + static_cast<size_t>(wz_lut_[static_cast<size_t>(zi)]);
        if (log_odds_[vidx] != 0) {
          known_mask |= (uint64_t{1} << zi);
        }
        if (log_odds_[vidx] < config_.l_occ_thresh) {
          continue;
        }

        const double wz = z_world_lut_[static_cast<size_t>(zi)];
        const bool is_ground_layer =
            (first_zi < 0 && wz <= r_z + 0.45) ||
            (first_zi >= 0 && wz <= first_z + config_.min_clearance);
        const float keep_t = is_ground_layer ? g_keep_t : b_keep_t;
        const float clear_t = is_ground_layer ? g_clear_t : b_clear_t;

        if (clear_t > 0.0f) {
          float age = cur_time_rel - last_hit_time_[vidx];
          if (age < 0.0f) {
            last_hit_time_[vidx] = cur_time_rel;
            age = 0.0f;
          }
          if (age > clear_t) {
            log_odds_[vidx] = 0;
            last_hit_time_[vidx] = 0.0f;
            if (col_occ_count_[cidx] > 0) {
              col_occ_count_[cidx]--;
            }
            continue;
          } else if (age > keep_t) {
            const int16_t step_decay = is_ground_layer ? 2 : 4;
            const int16_t decayed = static_cast<int16_t>(
                std::max<int>(0, static_cast<int>(log_odds_[vidx]) -
                                     static_cast<int>(step_decay)));
            log_odds_[vidx] = decayed;
            if (decayed < config_.l_occ_thresh) {
              if (col_occ_count_[cidx] > 0) {
                col_occ_count_[cidx]--;
              }
              continue;
            }
          }
        }

        if (first_zi < 0) {
          first_zi = zi;
          first_z = wz;
        }
        mask |= (uint64_t{1} << zi);
        if (last_hit_time_[vidx] > max_hit_t) {
          max_hit_t = last_hit_time_[vidx];
        }
      }

      if (mask != 0) {
        ColInfo &ci = cols_[row_off + static_cast<size_t>(iy)];
        ci.valid = true;
        ci.wx = wx;
        ci.wy = (static_cast<double>(gy) + 0.5) * resolution_;
        ci.z_low = first_z;
        ci.z_surf = first_z;
        ci.col_last_hit_time = max_hit_t;
        ci.occ_mask = mask;
        ci.known_mask = known_mask;
        ci.known_count = __builtin_popcountll(known_mask);
      }
    }
  }

  core::GroundEstimationContext ground_ctx;
  ground_ctx.nx = nx_;
  ground_ctx.ny = ny_;
  ground_ctx.nz = nz_;
  ground_ctx.origin_gx = origin_gx_;
  ground_ctx.origin_gy = origin_gy_;
  ground_ctx.origin_gz = origin_gz_;
  ground_ctx.resolution = resolution_;
  ground_ctx.inv_resolution = inv_resolution_;
  ground_ctx.robot_x = r_x;
  ground_ctx.robot_y = r_y;
  ground_ctx.robot_z = r_z;
  ground_ctx.robot_height = config_.robot_height;
  ground_ctx.step_height_thresh = config_.step_height_thresh;
  ground_ctx.cols = &cols_;
  ground_ctx.wz_lut = &wz_lut_;
  ground_ctx.z_world_lut = &z_world_lut_;
  ground_ctx.log_odds = &log_odds_;
  ground_ctx.last_miss_time = &last_miss_time_;
  core::estimateGround(ground_ctx, ground_z_, ground_z_smooth_, ground_valid_,
                       ground_gap_dist_, bfs_queue_);
  for (size_t i = 0; i < total_cols; ++i) {
    cols_[i].ground_z = ground_valid_[i]
                            ? ground_z_smooth_[i]
                            : std::numeric_limits<double>::quiet_NaN();
  }

  // Current floor under the robot: robust average of nearby valid ground.
  // Used only by the optional floating-run structural test.
  double robot_ground_z = 0.0;
  bool has_robot_ground = false;
  {
    const double g_radius =
        std::max(0.05, config_.overhead.robot_ground_radius);
    const int g_rad_cells =
        static_cast<int>(std::ceil(g_radius * inv_resolution_));
    const int rix =
        static_cast<int>(std::floor(r_x * inv_resolution_)) - origin_gx_;
    const int riy =
        static_cast<int>(std::floor(r_y * inv_resolution_)) - origin_gy_;
    double sum_g = 0.0;
    int cnt_g = 0;
    for (int dx = -g_rad_cells; dx <= g_rad_cells; ++dx) {
      const int ix = rix + dx;
      if (ix < 0 || ix >= nx_) {
        continue;
      }
      for (int dy = -g_rad_cells; dy <= g_rad_cells; ++dy) {
        const int iy = riy + dy;
        if (iy < 0 || iy >= ny_) {
          continue;
        }
        if (dx * dx + dy * dy > g_rad_cells * g_rad_cells) {
          continue;
        }
        const size_t idx =
            static_cast<size_t>(ix) * ny_sz + static_cast<size_t>(iy);
        if (ground_valid_[idx]) {
          sum_g += ground_z_smooth_[idx];
          ++cnt_g;
        }
      }
    }
    if (cnt_g > 0) {
      robot_ground_z = sum_g / static_cast<double>(cnt_g);
      has_robot_ground = true;
    }
  }

  // Stage 2.01: Column-level 2D passability projection (semantics module).
  {
    semantics::ColumnProjectionContext ctx;
    ctx.nx = nx_;
    ctx.ny = ny_;
    ctx.nz = nz_;
    ctx.resolution = resolution_;
    ctx.r_z = r_z;
    ctx.z_world_lut = &z_world_lut_;
    ctx.ground_valid = &ground_valid_;
    ctx.ground_z_smooth = &ground_z_smooth_;
    semantics::classifyColumns(ctx, config_.column, cols_);
  }

  // Stage 2.1: 3D free-space overhead component pass.  This runs after P1
  // and before slope/drop so a high structure with a known-free gap below
  // is not re-classified from the (possibly multi-level) ground reference.
  {
    semantics::OverheadComponentContext ctx;
    ctx.nx = nx_;
    ctx.ny = ny_;
    ctx.nz = nz_;
    ctx.resolution = resolution_;
    ctx.z_world_lut = &z_world_lut_;
    ctx.has_robot_ground = has_robot_ground;
    ctx.robot_ground_z = robot_ground_z;
    semantics::OverheadComponentConfig cfg;
    cfg.enabled = config_.overhead.free_space;
    cfg.use_robot_ground = config_.overhead.robot_ground;
    cfg.robot_ground_clearance_margin =
        config_.overhead.robot_ground_clearance_margin;
    cfg.robot_ground_min_component_cells =
        config_.overhead.robot_ground_min_component_cells;
    cfg.min_component_cells = config_.overhead.min_component_cells;
    cfg.z_tolerance = config_.overhead.z_tolerance;
    cfg.clearance_margin = config_.overhead.clearance_margin;
    cfg.robot_height = config_.robot_height;
    cfg.min_clearance = config_.min_clearance;
    cfg.gap_fill = config_.column.gap_fill;
    semantics::classifyOverheadComponents(ctx, cfg, cols_);
  }

  // Stage 2.15: Cross-view 3D overhead memory.  Preserve an overhead
  // structure that was confirmed from earlier views when a new viewpoint
  // (for example from a highland or a different yaw) makes P1 classify the
  // same occupied structure as BODY because the local ground reference moved.
  {
    semantics::OverheadMemoryContext ctx;
    ctx.nx = nx_;
    ctx.ny = ny_;
    ctx.nz = nz_;
    ctx.origin_gx = origin_gx_;
    ctx.origin_gy = origin_gy_;
    ctx.origin_gz = origin_gz_;
    ctx.resolution = resolution_;
    ctx.stamp_sec = input.stamp_sec;
    ctx.z_world_lut = &z_world_lut_;
    semantics::OverheadMemoryConfig cfg;
    cfg.enabled = config_.overhead.memory;
    cfg.use_slope_guard = config_.overhead.robot_ground;
    cfg.max_surface_slope =
        std::tan(config_.max_slope_deg * M_PI / 180.0) * 1.15;
    cfg.min_views = config_.overhead.memory_min_views;
    cfg.min_component_cells = config_.overhead.memory_min_component_cells;
    cfg.z_tolerance = config_.overhead.z_tolerance;
    cfg.lifetime_sec = config_.overhead.memory_lifetime;
    overhead_memory_.apply(ctx, cfg, cols_);
  }
  {
    int candidates = 0, comp_cols = 0;
    for (const auto &ci : cols_) {
      if (!ci.valid)
        continue;
      if (ci.free_overhead_candidate)
        ++candidates;
      if (ci.free_overhead_component)
        ++comp_cols;
    }
    output.overhead_candidates = candidates;
    output.overhead_component_columns = comp_cols;
  }

  // Stage 2.2: Morphological denoising of BODY_OBSTACLE (drop isolated
  // 0-neighbor specks when config_.min_body_obs_neighbors == 1).
  for (size_t i = 0; i < total_cols; ++i) {
    raw_body_obs_[i] = cols_[i].has_body_obs ? 1 : 0;
  }
  for (int ix = 0; ix < nx_; ++ix) {
    const size_t row_off = static_cast<size_t>(ix) * ny_sz;
    for (int iy = 0; iy < ny_; ++iy) {
      const size_t idx = row_off + static_cast<size_t>(iy);
      if (!raw_body_obs_[idx]) {
        continue;
      }
      int nbr_obs = 0;
      for (int dx = -1; dx <= 1; ++dx) {
        const int nix = ix + dx;
        if (nix < 0 || nix >= nx_) {
          continue;
        }
        for (int dy = -1; dy <= 1; ++dy) {
          if (dx == 0 && dy == 0) {
            continue;
          }
          const int niy = iy + dy;
          if (niy < 0 || niy >= ny_) {
            continue;
          }
          if (raw_body_obs_[static_cast<size_t>(nix) * ny_sz +
                            static_cast<size_t>(niy)]) {
            nbr_obs++;
          }
        }
      }
      if (nbr_obs < config_.min_body_obs_neighbors) {
        cols_[idx].has_body_obs = false;
      }
    }
  }

  semantics::SlopeDropConfig slope_cfg;
  slope_cfg.max_slope_deg = config_.max_slope_deg;
  slope_cfg.step_height_thresh = config_.step_height_thresh;
  slope_cfg.max_drop_height = config_.max_drop_height;
  slope_cfg.drop_slope_tan = config_.drop_slope_tan;
  slope_cfg.drop_lookahead_dist = config_.drop_lookahead_dist;
  slope_cfg.terrain_analysis_max_range = config_.terrain_analysis_max_range;
  slope_cfg.min_clearance = config_.min_clearance;
  slope_cfg.self_filter_radius = config_.self_filter_radius;

  semantics::SlopeDropContext slope_ctx;
  slope_ctx.nx = nx_;
  slope_ctx.ny = ny_;
  slope_ctx.resolution = resolution_;
  slope_ctx.robot_x = r_x;
  slope_ctx.robot_y = r_y;
  slope_ctx.cols = &cols_;
  slope_ctx.ground_valid = &ground_valid_;
  slope_ctx.ground_z_smooth = &ground_z_smooth_;
  slope_ctx.nbr_dist_lut = &nbr_dist_lut_;
  slope_ctx.z_smooth = &z_smooth_;
  slope_ctx.z_smooth_valid = &z_smooth_valid_;
  slope_ctx.sem_grid = &sem_grid_;
  slope_ctx.scratch = &raw_body_obs_;
  semantics::classifySlopeDrop(slope_ctx, slope_cfg);

  semantics::TemporalFilterContext temporal_ctx;
  temporal_ctx.nx = nx_;
  temporal_ctx.ny = ny_;
  temporal_ctx.origin_gx = origin_gx_;
  temporal_ctx.origin_gy = origin_gy_;
  temporal_ctx.resolution = resolution_;
  temporal_ctx.robot_x = r_x;
  temporal_ctx.robot_y = r_y;
  temporal_ctx.self_filter_radius = config_.self_filter_radius;
  temporal_ctx.sem_grid = &sem_grid_;
  temporal_ctx.cols = &cols_;
  temporal_ctx.obs_confirm_cnt = &obs_confirm_cnt_;
  temporal_ctx.obs_active = &obs_active_;
  temporal_ctx.obs_sem = &obs_sem_;
  temporal_ctx.obs_z = &obs_z_;
  temporal_ctx.ov_confirm_cnt = &ov_confirm_cnt_;
  temporal_ctx.ov_active = &ov_active_;
  temporal_ctx.ov_z = &ov_z_;
  temporal_ctx.active_obs_grid = &active_obs_grid_;
  semantics::applyTemporalFilter(temporal_ctx);

  semantics::TerrainProjectionContext projection_ctx;
  projection_ctx.nx = nx_;
  projection_ctx.ny = ny_;
  projection_ctx.origin_gx = origin_gx_;
  projection_ctx.origin_gy = origin_gy_;
  projection_ctx.resolution = resolution_;
  projection_ctx.robot_x = r_x;
  projection_ctx.robot_y = r_y;
  projection_ctx.robot_z = r_z;
  projection_ctx.self_filter_radius = config_.self_filter_radius;
  projection_ctx.pub_ground = pub_ground;
  projection_ctx.pub_overhead = pub_overhead;
  projection_ctx.pub_debug = pub_debug;
  projection_ctx.cols = &cols_;
  projection_ctx.active_obs_grid = &active_obs_grid_;
  projection_ctx.obs_sem = &obs_sem_;
  projection_ctx.obs_z = &obs_z_;
  projection_ctx.ov_active = &ov_active_;
  projection_ctx.ov_z = &ov_z_;
  projection_ctx.terrain_grid = &terrain_grid_buf_;
  projection_ctx.ground_pts = &ground_pts_buf_;
  projection_ctx.obs_pts = &obs_pts_buf_;
  projection_ctx.overhead_pts = &overhead_pts_buf_;
  projection_ctx.debug_pts = &debug_pts_buf_;
  semantics::projectTerrain(projection_ctx);

  output.terrain_grid.swap(terrain_grid_buf_);
  output.ground_points.swap(ground_pts_buf_);
  output.obstacle_points.swap(obs_pts_buf_);
  output.overhead_points.swap(overhead_pts_buf_);
  output.debug_points.swap(debug_pts_buf_);
  terrain_grid_buf_.resize(static_cast<size_t>(nx_) * static_cast<size_t>(ny_),
                           -1);
  output.valid = true;
  output.grid_origin_x = grid_origin_x;
  output.grid_origin_y = grid_origin_y;
  output.grid_origin_z = r_z;
  output.width = nx_;
  output.height = ny_;
  output.resolution = resolution_;
  return true;
}

} // namespace pipeline
} // namespace rog_terrain_perception
