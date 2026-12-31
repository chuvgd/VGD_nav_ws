#include "rog_terrain_perception/pipeline/terrain_pipeline.hpp"

#include "rog_terrain_perception/semantics/column_features.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>

#include "rog_terrain_perception/semantics/temporal_filter.hpp"
#include "rog_terrain_perception/semantics/terrain_projection.hpp"

namespace rog_terrain_perception {
namespace pipeline {

namespace {
inline double elapsedUs(std::chrono::steady_clock::time_point t0,
                        std::chrono::steady_clock::time_point t1) {
  return std::chrono::duration<double, std::micro>(t1 - t0).count();
}
// A single scan may confirm a solid face only when multiple adjacent
// columns have measured vertical extent inside the collision envelope.
// Never use gap filling, old hits or a horizontal sheet as vertical evidence.
bool freshVerticalSpan(const core::VoxelBitboardMap &map, size_t col,
                       double floor, const TerrainConfig &cfg) {
  const double dz = map.resolution_z_;
  const double low = floor + cfg.min_clearance;
  const double high = floor + cfg.robot_height + cfg.clearance_margin;
  const int first = std::max(0, int(std::floor(low / dz)) - map.origin_gz_);
  const int last =
      std::min(map.nz_ - 1, int(std::floor(high / dz)) - map.origin_gz_);
  double bottom = high;
  for (int z = first; z <= last; ++z) {
    const auto idx = col * map.nz_ + map.wz_lut_[z];
    if (!(map.col_occ_bits_[col] & (uint64_t{1} << z)) ||
        map.voxels_[idx].last_frame != (0x80u | map.frame_tag_))
      continue;
    const auto bounds = map.hit_bounds_[idx];
    const double base = map.z_world_lut_[z] - dz * .5;
    const double lo = base + (bounds >> 4) * dz / 16;
    const double hi = base + ((bounds & 15) + 1) * dz / 16;
    if (lo >= low && hi <= high && hi > lo) {
      bottom = std::min(bottom, hi);
      if (lo - bottom >= std::max(dz, cfg.min_clearance * .5))
        return true;
    }
  }
  return false;
}

// A small component must not earn a second confirmation
// from the same cached returns. Use the immutable post-denoise labels and
// keep confirmed obstacles, steps and drops on their normal decay path.
void checkSparseSupport(const core::VoxelBitboardMap &map,
                        const std::vector<SemanticType> &labels,
                        std::vector<ActiveColumn> &cols,
                        const TerrainConfig &cfg,
                        const semantics::MultiLayerScratch &ground) {
  const int ny = map.ny_;
  for (size_t i = 0; i < labels.size(); ++i) {
    if (labels[i] != SemanticType::BODY_OBSTACLE ||
        cols[i].has_body_obs != ActiveColumn::SupportedBody)
      continue;
    const int x = i / ny, y = i % ny;
    const auto ring = map.colIndex(map.origin_gx_ + x, map.origin_gy_ + y);
    if (map.obs_active_[ring])
      continue;
    // A fresh floor hit is not a vote for a stale obstacle higher up.
    // Inspect the actual collision band before accepting column support.
    const int zi =
        static_cast<int>(std::floor(cols[i].body_z / map.resolution_z_)) -
        map.origin_gz_;
    const auto freshBody = [&](size_t col) {
      for (int z = std::max(0, zi - 1); z <= std::min(map.nz_ - 1, zi + 1); ++z)
        if ((map.col_occ_bits_[col] & (uint64_t{1} << z)) &&
            map.voxels_[col * map.nz_ + map.wz_lut_[z]].last_frame ==
                (0x80u | map.frame_tag_))
          return true;
      return false;
    };
    if (freshBody(ring)) {
      if (ground.ref_ground_valid[i] &&
          freshVerticalSpan(map, ring, ground.ref_ground_z[i], cfg))
        cols[i].has_body_obs = ActiveColumn::DenseBody;
      continue;
    }
    const bool measured = zi >= 0 && zi < map.nz_ &&
                          (map.col_occ_bits_[ring] & (uint64_t{1} << zi));
    // A ray through the collision band contradicts this particular
    // column, even when neighbouring columns are occupied.
    if (measured && map.voxels_[ring * map.nz_ + map.wz_lut_[zi]].last_frame ==
                        map.frame_tag_) {
      cols[i].has_body_obs = ActiveColumn::CachedBody;
      continue;
    }
    // Closing may place the collision reference in a gap. Retain
    // column support here so narrow overhead protrusions are preserved.
    if (!measured && semantics::hasFreshHit(map, ring))
      continue;
    int neighbours = 0;
    bool fresh = false;
    for (int u = std::max(0, x - 1); u <= std::min(map.nx_ - 1, x + 1); ++u)
      for (int v = std::max(0, y - 1); v <= std::min(ny - 1, y + 1); ++v) {
        if ((u == x && v == y) ||
            labels[u * ny + v] != SemanticType::BODY_OBSTACLE)
          continue;
        ++neighbours;
        fresh |=
            freshBody(map.colIndex(map.origin_gx_ + u, map.origin_gy_ + v));
      }
    if (neighbours <= 1 && !fresh)
      cols[i].has_body_obs = ActiveColumn::CachedBody;
  }
}
} // namespace

void TerrainPipeline::initialize(const TerrainConfig &config) {
  config_ = config;
  map_.initialize(config_);
  structures_.clear();
  slope_scratch_.previous_ground.clear();

  const size_t total_cols =
      static_cast<size_t>(map_.nx_) * static_cast<size_t>(map_.ny_);

  ray_endpoints_.clear();
  ray_endpoints_.reserve(16384);
  boundary_dedup_.fill(BoundarySlot{});
  boundary_dedup_gen_ = 0;

  active_cols_.assign(total_cols, ActiveColumn{});
  sem_grid_.assign(total_cols, SemanticType::UNKNOWN);
  active_obs_grid_.assign(total_cols, 0);

  terrain_grid_buf_.assign(total_cols, -1);
  ground_pts_buf_.reserve(8192);
  obs_pts_buf_.reserve(4096);
  overhead_pts_buf_.reserve(1024);
  debug_pts_buf_.reserve(8192);

  // Resolution-independent physical slope window (~0.15 m half-width;
  // at 5 cm -> radius 3 (7x7); at 2.5 cm -> radius 6 (13x13)).
  slope_radius_ =
      std::clamp(static_cast<int>(std::lround(0.15 / map_.resolution_)), 2, 6);
  const int slope_size = 2 * slope_radius_ + 1;
  nbr_dist_lut_.assign(
      static_cast<size_t>(slope_size) * static_cast<size_t>(slope_size), 0.0);
  for (int dx = -slope_radius_; dx <= slope_radius_; ++dx) {
    for (int dy = -slope_radius_; dy <= slope_radius_; ++dy) {
      const int idx = (dx + slope_radius_) * slope_size + (dy + slope_radius_);
      nbr_dist_lut_[static_cast<size_t>(idx)] =
          std::hypot(static_cast<double>(dx), static_cast<double>(dy)) *
          map_.resolution_;
    }
  }

  time_origin_set_ = false;
  time_origin_sec_ = 0.0;
  has_last_stamp_ = false;
  last_stamp_sec_ = 0.0;
  has_published_ = false;
  last_publish_sec_ = 0.0;
  has_last_decay_ = false;
  last_decay_sec_ = 0.0;
}

void TerrainPipeline::updateRuntimeConfig(const TerrainConfig &config) {
  config_ = config;
  map_.updateConfig(config_);
  structures_.clear();
  slope_scratch_.previous_ground.clear();
}

bool TerrainPipeline::processCloud(const TerrainPipelineInput &input,
                                   TerrainPipelineOutput &output) {
  using Clock = std::chrono::steady_clock;
  const auto t_start = Clock::now();
  output.valid = false;
  output.timings = PipelineTimings{};

  if (has_last_stamp_ && (input.stamp_sec <= last_stamp_sec_ ||
                          input.stamp_sec - last_stamp_sec_ > .35))
    slope_scratch_.previous_ground.clear();

  // Reset cleanly on backward timestamp jumps (rosbag replay / restart).
  if (has_last_stamp_ && input.stamp_sec + 1e-3 < last_stamp_sec_) {
    map_.reset();
    structures_.clear();
    time_origin_sec_ = input.stamp_sec;
    time_origin_set_ = true;
    has_published_ = false;
    last_publish_sec_ = input.stamp_sec;
    has_last_decay_ = false;
    last_decay_sec_ = input.stamp_sec;
  }
  if (!time_origin_set_) {
    time_origin_sec_ = input.stamp_sec;
    time_origin_set_ = true;
  }
  last_stamp_sec_ = input.stamp_sec;
  has_last_stamp_ = true;

  const double rel_sec = std::max(0.0, input.stamp_sec - time_origin_sec_);
  const uint16_t cur_tick = static_cast<uint16_t>(
      static_cast<uint64_t>(std::floor(rel_sec * 100.0)) & 0xFFFFu);

  const double r_x = input.rx;
  const double r_y = input.ry;
  const double r_z = input.rz;
  const double sx = input.sx;
  const double sy = input.sy;
  const double sz = input.sz;

  const int new_ox =
      static_cast<int>(std::floor(r_x * map_.inv_resolution_)) - map_.half_nx_;
  const int new_oy =
      static_cast<int>(std::floor(r_y * map_.inv_resolution_)) - map_.half_ny_;
  const int new_oz = static_cast<int>(
      std::floor((r_z - config_.z_lower_margin) * map_.inv_resolution_z_));
  map_.slideWindow(new_ox, new_oy, new_oz);
  map_.clearSelfCylinder(r_x, r_y, r_z);

  const uint8_t frame_tag = map_.nextFrameTag();
  const bool do_raycast = config_.enable_raycasting && input.have_sensor_origin;

  // O(1) reset of L1-resident out-of-range ray deduplication table.
  if (do_raycast) {
    if (++boundary_dedup_gen_ == 0) {
      boundary_dedup_.fill(BoundarySlot{});
      boundary_dedup_gen_ = 1;
    }
  }
  auto isDuplicateBoundaryRay = [&](int egx, int egy, int egz) -> bool {
    const uint64_t key =
        (static_cast<uint64_t>(static_cast<uint32_t>(egx)) << 42) ^
        (static_cast<uint64_t>(static_cast<uint32_t>(egy)) << 21) ^
        static_cast<uint64_t>(static_cast<uint32_t>(egz));
    size_t slot = static_cast<size_t>((key * 11400714819323198485ULL) >> 51) &
                  kBoundaryDedupMask;
    for (int probe = 0; probe < 8; ++probe) {
      BoundarySlot &entry = boundary_dedup_[slot];
      if (entry.gen != boundary_dedup_gen_) {
        entry.gen = boundary_dedup_gen_;
        entry.key = key;
        return false;
      }
      if (entry.key == key) {
        return true;
      }
      slot = (slot + 1) & kBoundaryDedupMask;
    }
    return false;
  };

  const double max_range_sq = config_.max_data_range * config_.max_data_range;
  const double self_radius_sq =
      config_.self_filter_radius * config_.self_filter_radius;

  // Stage 1a (Pass 1): Order-independent endpoint hit marking + deduplication.
  ray_endpoints_.clear();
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

    bool mark_hit = true;
    double ex = px, ey = py, ez = pz;
    if (dist_sq > max_range_sq) {
      mark_hit = false;
      const double scale = config_.max_data_range / std::sqrt(dist_sq);
      ex = sx + dx * scale;
      ey = sy + dy * scale;
      ez = sz + dz * scale;
    }
    const int egx = static_cast<int>(std::floor(ex * map_.inv_resolution_));
    const int egy = static_cast<int>(std::floor(ey * map_.inv_resolution_));
    const int egz = static_cast<int>(std::floor(ez * map_.inv_resolution_z_));

    const bool in_grid =
        (egx >= map_.origin_gx_ && egx < map_.origin_gx_ + map_.nx_ &&
         egy >= map_.origin_gy_ && egy < map_.origin_gy_ + map_.ny_ &&
         egz >= map_.origin_gz_ && egz < map_.origin_gz_ + map_.nz_);

    if (mark_hit && in_grid) {
      const bool first_hit = map_.markHit(egx, egy, egz, frame_tag, cur_tick,
                                          ez * map_.inv_resolution_z_ - egz);
      if (do_raycast && first_hit) {
        ray_endpoints_.push_back({ex, ey, ez, egx, egy, egz, true});
      }
    } else if (do_raycast && !isDuplicateBoundaryRay(egx, egy, egz)) {
      ray_endpoints_.push_back({ex, ey, ez, egx, egy, egz, false});
    }
  }
  const auto t_hits = Clock::now();

  // Stage 1b (Pass 2): Parallel / sequential DDA free-space raycasting.
  if (do_raycast && !ray_endpoints_.empty()) {
    core::castRaysBatch(map_, sx, sy, sz, r_z, config_.min_clearance,
                        ray_endpoints_, frame_tag, config_.enable_parallel,
                        &ray_scratch_);
  }
  const auto t_ray = Clock::now();

  const double min_pub_dt = 1.0 / std::max(0.5, config_.publish_rate);
  const bool will_publish =
      !has_published_ ||
      (input.stamp_sec - last_publish_sec_) >= min_pub_dt - 1e-3;
  const double semantic_dt =
      1.0 / std::max(config_.publish_rate, config_.semantic_rate);
  if (!map_.window_initialized_ ||
      (!will_publish && has_last_decay_ &&
       input.stamp_sec - last_decay_sec_ < semantic_dt - 1e-3)) {
    return false;
  }

  // Use the same tick boundaries as hit_tick, even with jittery cloud stamps.
  const double decay_dt =
      has_last_decay_
          ? (std::floor(rel_sec * 100.) -
             std::floor((last_decay_sec_ - time_origin_sec_) * 100.)) /
                100.
          : 0.;
  has_last_decay_ = true;
  last_decay_sec_ = input.stamp_sec;

  // Stage 1c: Sparse dt-scaled temporal decay (visits ONLY set bits).
  map_.applySparseDecay(r_z, cur_tick, decay_dt);
  const auto t_decay = Clock::now();

  // Stage 2: Parallel bitwise multi-layer Z-interval extraction.
  semantics::extractColumnLayers(map_, config_, multi_layer_scratch_.col_layers,
                                 &multi_layer_scratch_.col_layer_count);
  const auto t_layers = Clock::now();

  // Stage 3: 3D robot-seeded 0-1 BFS traversability + obstacle/overhead split.
  multi_layer_scratch_.stamp = input.stamp_sec;
  multi_layer_scratch_.grade_x = input.grade_x;
  multi_layer_scratch_.grade_y = input.grade_y;
  semantics::solveMultiLayerTraversability(map_, config_, r_x, r_y, r_z,
                                           multi_layer_scratch_, active_cols_);
  const auto t_bfs = Clock::now();

  // Stage 4: Parallel active-layer slope, soft traversal cost & drop-off.
  semantics::classifySlopeDrop(
      map_.nx_, map_.ny_, map_.origin_gx_, map_.origin_gy_, map_.resolution_,
      r_x, r_y, slope_radius_, nbr_dist_lut_, active_cols_, config_,
      slope_scratch_, sem_grid_, {sx, sy, sz, input.have_sensor_origin});
  const auto t_slope = Clock::now();

  if (config_.sparse_beam_evidence)
    checkSparseSupport(map_, sem_grid_, active_cols_, config_,
                       multi_layer_scratch_);

  if (config_.structure_memory_sec > 0.) {
    observeStructures(input.stamp_sec, r_x, r_y, r_z);
    recallStructures(input.stamp_sec);
  }

  // Stage 5: 2-frame Schmitt-trigger temporal hysteresis.
  semantics::applyTemporalFilter(map_, r_x, r_y, config_.self_filter_radius,
                                 config_.enable_parallel, sem_grid_,
                                 active_cols_, active_obs_grid_,
                                 input.stamp_sec, config_.drop_hold_sec);

  if (!will_publish)
    return false;
  has_published_ = true;
  last_publish_sec_ = input.stamp_sec;
  // Stage 6: Nav2 OccupancyGrid (with optional soft slope cost) & PointCloud2.
  semantics::TerrainProjectionOptions proj_opts;
  proj_opts.robot_x = r_x;
  proj_opts.robot_y = r_y;
  proj_opts.robot_z = r_z;
  proj_opts.self_filter_radius = config_.self_filter_radius;
  proj_opts.emit_free_cells = config_.emit_free_cells;
  proj_opts.enable_soft_slope_cost = config_.enable_soft_slope_cost;
  proj_opts.pub_ground = input.pub_ground;
  proj_opts.pub_overhead = input.pub_overhead;
  proj_opts.pub_debug = input.pub_debug;
  output.semantic_points.clear();
  if (input.pub_semantic)
    proj_opts.semantic_points = &output.semantic_points;
  semantics::projectTerrain(map_, proj_opts, active_cols_, active_obs_grid_,
                            terrain_grid_buf_, ground_pts_buf_, obs_pts_buf_,
                            overhead_pts_buf_, debug_pts_buf_);
  const auto t_end = Clock::now();

  size_t occ_cols = 0;
  for (uint64_t b : map_.col_occ_bits_) {
    if (b != 0) {
      ++occ_cols;
    }
  }

  output.terrain_grid.swap(terrain_grid_buf_);
  output.ground_points.swap(ground_pts_buf_);
  output.obstacle_points.swap(obs_pts_buf_);
  output.overhead_points.swap(overhead_pts_buf_);
  output.debug_points.swap(debug_pts_buf_);
  const size_t total_cols =
      static_cast<size_t>(map_.nx_) * static_cast<size_t>(map_.ny_);
  if (terrain_grid_buf_.size() != total_cols) {
    terrain_grid_buf_.resize(total_cols, -1);
  }

  output.timings.pass1_hits_us = elapsedUs(t_start, t_hits);
  output.timings.pass2_raycast_us = elapsedUs(t_hits, t_ray);
  output.timings.decay_us = elapsedUs(t_ray, t_decay);
  output.timings.layer_extract_us = elapsedUs(t_decay, t_layers);
  output.timings.bfs_traversability_us = elapsedUs(t_layers, t_bfs);
  output.timings.slope_drop_us = elapsedUs(t_bfs, t_slope);
  output.timings.temporal_project_us = elapsedUs(t_slope, t_end);
  output.timings.total_us = elapsedUs(t_start, t_end);
  output.timings.ray_count = ray_endpoints_.size();
  output.timings.occupied_columns = occ_cols;

  output.valid = true;
  output.grid_origin_x =
      static_cast<double>(map_.origin_gx_) * map_.resolution_;
  output.grid_origin_y =
      static_cast<double>(map_.origin_gy_) * map_.resolution_;
  output.grid_origin_z = r_z;
  output.width = map_.nx_;
  output.height = map_.ny_;
  output.resolution = map_.resolution_;
  return true;
}

} // namespace pipeline
} // namespace rog_terrain_perception
