#include "rog_terrain_perception/semantics/slope_drop.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <limits>

#ifdef ROG_TERRAIN_USE_TBB
#include <tbb/parallel_for.h>
#endif

namespace rog_terrain_perception {
namespace semantics {

namespace {
// Unit normals from opposite pairs. Do not differentiate across a hole,
// projected floor, step or clearance boundary.
// Recheck uncertain normals on a wider, centred footprint. Opposite
// samples cancel the intercept. Reject incomplete quadrants, terrace
// boundaries and bends instead of extrapolating through them.
bool refineNormal(int x, int y, int nx, int ny, int radius, double res,
                  double dz, const std::vector<ActiveColumn> &cols,
                  const SlopeDropScratch &scratch, double &gx, double &gy) {
  if (x < radius || y < radius || x + radius >= nx || y + radius >= ny)
    return false;
  const int center = x * ny + y;
  const double height = scratch.z_smooth[center];
  double xx = 0, xy = 0, yy = 0, xz = 0, yz = 0, zz = 0;
  int pairs = 0;
  for (int u = 0; u <= radius; ++u) {
    for (int v = u ? -radius : 1; v <= radius; ++v) {
      if (u * u + v * v > radius * radius)
        continue;
      const int d = u * ny + v;
      const int a = center + d, b = center - d;
      for (int i : {a, b}) {
        if (!scratch.z_smooth_valid[i] || !cols[i].from_real_layer ||
            cols[i].has_overhead != cols[center].has_overhead)
          return false;
      }
      const double za = scratch.z_smooth[a], zb = scratch.z_smooth[b];
      if (std::abs(.5 * (za + zb) - height) > dz)
        return false;
      const double h = .5 * (za - zb);
      const double dx = u * res, dy = v * res;
      xx += dx * dx;
      xy += dx * dy;
      yy += dy * dy;
      xz += dx * h;
      yz += dy * h;
      zz += h * h;
      ++pairs;
    }
  }
  const double det = xx * yy - xy * xy;
  if (det <= 0)
    return false;
  const double ax = (yy * xz - xy * yz) / det;
  const double ay = (xx * yz - xy * xz) / det;
  if (zz - ax * xz - ay * yz > pairs * dz * dz / 16 ||
      std::hypot(ax - gx, ay - gy) * radius * res > dz * .5)
    return false;
  gx = ax;
  gy = ay;
  return true;
}

struct Patch {
  float x{}, y{}, z{};
  int region{};
  float height{};
  bool reliable{};
  float variance{};
};

// Estimate output height only after collision, ledge and clearance decisions.
// Symmetric samples on a continuous, nearly level surface cancel a constant
// grade. Refuse incomplete neighbourhoods and height jumps.
void estimateGround(int nx, int ny, double res, double dz, double step,
                    const std::vector<ActiveColumn> &cols,
                    const std::vector<SemanticType> &labels,
                    std::vector<Patch> &patches) {
  for (int x = 2; x < nx - 2; ++x) {
    for (int y = 2; y < ny - 2; ++y) {
      const int i = x * ny + y;
      if (labels[i] != SemanticType::SURFACE || !cols[i].from_real_layer ||
          cols[i].has_overhead)
        continue;
      const double raw = cols[i].surface_z;
      double sum = 0, sq = 0, gx = 0, gy = 0;
      int count = 0;
      for (int u = 0; u <= 2; ++u) {
        for (int v = u ? -2 : 1; v <= 2; ++v) {
          const int d = u * ny + v;
          const int a = i + d, b = i - d;
          if (!cols[a].from_real_layer || !cols[b].from_real_layer ||
              cols[a].has_overhead || cols[b].has_overhead ||
              labels[a] != SemanticType::SURFACE ||
              labels[b] != SemanticType::SURFACE)
            continue;
          const double da = cols[a].surface_z - raw;
          const double db = cols[b].surface_z - raw;
          if (std::max(std::abs(da), std::abs(db)) >= std::min(step, 2 * dz))
            continue;
          const double h = .5 * (da + db);
          sum += h;
          sq += h * h;
          gx += u * (da - db);
          gy += v * (da - db);
          ++count;
        }
      }
      // For a complete 5x5 stencil sum(u^2) = sum(v^2) = 50.
      if (count != 12 || std::hypot(gx, gy) > 50 * res * .15)
        continue;
      const double mean = sum / count;
      const double variance = std::max(0., sq / count - mean * mean);
      if (variance > dz * dz / 4 || std::abs(mean) > dz)
        continue;
      auto &p = patches[i];
      p.reliable = true;
      p.height = float(raw + .9 * mean);
      p.variance = float(variance / count + dz * dz / 256);
    }
  }
}

std::vector<Patch> segmentGround(int nx, int ny, double res, double dz,
                                 const TerrainConfig &cfg,
                                 const std::vector<ActiveColumn> &cols,
                                 SlopeDropScratch &scratch) {
  const auto &z = scratch.z_smooth;
  std::vector<Patch> patches(z.size());
  const double limit = std::tan(cfg.max_slope_deg * M_PI / 180.);
  const double edge = std::min(cfg.step_height_thresh, res * limit + dz * .5);
  const auto valid = [&](int i) {
    return scratch.z_smooth_valid[i] && cols[i].from_real_layer &&
           !cols[i].has_overhead;
  };
  for (int x = 1; x + 1 < nx; ++x) {
    for (int y = 1; y + 1 < ny; ++y) {
      const int i = x * ny + y;
      if (!valid(i))
        continue;
      bool supported = true;
      for (int j : {i - ny, i + ny, i - 1, i + 1}) {
        if (!valid(j) ||
            std::abs(cols[i].surface_z - cols[j].surface_z) >= edge) {
          supported = false;
          break;
        }
      }
      if (!supported)
        continue;
      const double gx = (z[i + ny] - z[i - ny]) / (2 * res);
      const double gy = (z[i + 1] - z[i - 1]) / (2 * res);
      const double inv = 1 / std::sqrt(1 + gx * gx + gy * gy);
      patches[i] = {float(-gx * inv), float(-gy * inv), float(inv), 0,
                    cols[i].surface_z};
    }
  }
  // Four-connected components. Require both normal agreement and a
  // small symmetric point-to-plane error, even for parallel terraces.
  const double cos_tol = std::cos(8.0 * M_PI / 180.);
  const double flat_cos = std::cos(.55 * cfg.max_slope_deg * M_PI / 180.);
  std::vector<int> queue;
  for (int seed = ny; seed < (nx - 1) * ny; ++seed) {
    if (!patches[seed].z || patches[seed].region)
      continue;
    patches[seed].region = seed;
    queue.clear();
    queue.push_back(seed);
    for (size_t k = 0; k < queue.size(); ++k) {
      const int i = queue[k];
      const auto &p = patches[i];
      for (int d : {-ny, ny, -1, 1}) {
        const int j = i + d;
        auto &q = patches[j];
        if (!q.z || q.region || p.x * q.x + p.y * q.y + p.z * q.z < cos_tol)
          continue;
        const double dx = d == ny ? res : d == -ny ? -res : 0.;
        const double dy = d == 1 ? res : d == -1 ? -res : 0.;
        const double h = cols[j].surface_z - cols[i].surface_z;
        if (std::abs(dx * p.x + dy * p.y + h * p.z) > dz * .5 ||
            std::abs(dx * q.x + dy * q.y + h * q.z) > dz * .5)
          continue;
        q.region = seed;
        queue.push_back(j);
      }
    }
    if (queue.size() < 6)
      continue;
    for (int i : queue) {
      auto &p = patches[i];
      if (p.z < flat_cos)
        continue;
      // Symmetric pairs preserve a constant gradient. The median rejects
      // a single noisy direction. Leave rising edges and small regions raw.
      double pairs[4];
      int count = 0;
      for (int d : {1, ny, ny - 1, ny + 1}) {
        const auto &a = patches[i - d], &b = patches[i + d];
        if (a.region != seed || b.region != seed || a.z < flat_cos ||
            b.z < flat_cos)
          continue;
        pairs[count++] = .5 * (cols[i - d].surface_z + cols[i + d].surface_z);
      }
      if (count < 2)
        continue;
      std::sort(pairs, pairs + count);
      const double h = .5 * (pairs[(count - 1) / 2] + pairs[count / 2]);
      if (std::abs(h - cols[i].surface_z) > .5 * dz)
        continue;
      // Directional disagreement bounds the precision of this estimate.
      // The quantization floor prevents a perfectly flat patch from locking.
      double variance = 0;
      for (int k = 0; k < count; ++k)
        variance += (pairs[k] - h) * (pairs[k] - h);
      p.variance = float(variance / count + dz * dz / 256);
      p.reliable = true;
      p.height = float(.75 * h + .25 * cols[i].surface_z);
      scratch.z_smooth[i] = .5 * (z[i] + p.height);
    }
  }
  return patches;
}
// A lower return can lie beyond the normal search radius: the upper lip
// hides a strip of floor. Extend only along the viewing direction, and
// only accept a measured landing consistent with the lip's shadow.
bool isDropEdge(int x, int y, int nx, int ny, double res, double wx, double wy,
                const TerrainConfig &cfg, const std::vector<ActiveColumn> &cols,
                const SensorOrigin &sensor) {
  const auto &top = cols[x * ny + y];
  const double z = top.surface_z;
  const double dz = cfg.resolution_z > 0 ? cfg.resolution_z : res;
  const bool any_step = cfg.max_drop_height == 0.;
  const double max_slope_tan = std::tan(cfg.max_slope_deg * M_PI / 180.0);
  const auto height = [](const ActiveColumn &c) {
    return c.has_surface ? c.surface_z : c.observed_z;
  };
  const auto lowerPatch = [&](int u, int v, double lower) {
    // A small configured minimum must not force a large measured landing
    // to agree to sub-voxel precision. Keep the minimum for every vote.
    const double scale = z - lower >= 3 * dz ? z - lower : cfg.max_drop_height;
    const double tolerance = any_step ? 2 * dz : std::min(.5 * scale, 2 * dz);
    int support = 0;
    for (int i = std::max(0, u - 1); i <= std::min(nx - 1, u + 1); ++i)
      for (int j = std::max(0, v - 1); j <= std::min(ny - 1, v + 1); ++j) {
        const auto &c = cols[i * ny + j];
        if ((c.has_surface || c.observed) && !c.has_body_obs &&
            std::abs(height(c) - lower) <= tolerance && z > height(c) &&
            z - height(c) >= cfg.max_drop_height && ++support >= 3)
          return true;
      }
    return false;
  };
  const double above = sensor.z - z;
  const bool shadow =
      sensor.valid && above > dz && top.from_real_layer && !top.has_overhead;
  int votes = 0;
  for (int dx = -1; dx <= 1; ++dx)
    for (int dy = -1; dy <= 1; ++dy) {
      if (!dx && !dy)
        continue;
      const double norm = dx && dy ? std::sqrt(2.) : 1.;
      const double step_d = res * norm;
      const double along = ((wx - sensor.x) * dx + (wy - sensor.y) * dy) / norm;
      const bool outward = shadow && along > 0;
      const double limit =
          outward
              ? std::max(
                    cfg.drop_lookahead_dist,
                    std::min(cfg.terrain_analysis_max_range,
                             // A deep landing can lie farther behind
                             // the lip than the sensor is in front.
                             along * std::max(1., cfg.z_lower_margin / above) +
                                 cfg.drop_lookahead_dist))
              : cfg.drop_lookahead_dist;
      // Detect a genuine continuous downward ramp behind the candidate lip
      // using consistent multi-step descent (minimum of 1-step & 2-step grades
      // above ~6 deg). Flat plateaus with LiDAR noise stay at 0.0, preserving
      // full-range 150mm cliff shadow detection while rejecting 15-20 deg ramps.
      double ramp_descent_tan = 0.0;
      {
        const int bx1 = x - dx, by1 = y - dy;
        const int bx2 = x - 2 * dx, by2 = y - 2 * dy;
        if (bx1 >= 0 && bx1 < nx && by1 >= 0 && by1 < ny && bx2 >= 0 &&
            bx2 < nx && by2 >= 0 && by2 < ny) {
          const auto &c1 = cols[bx1 * ny + by1];
          const auto &c2 = cols[bx2 * ny + by2];
          if (c1.has_surface && !c1.has_body_obs && c2.has_surface &&
              !c2.has_body_obs) {
            const double g1 = (height(c1) - z) / step_d;
            const double g2 = (height(c2) - height(c1)) / step_d;
            const double gmin = std::min(g1, g2);
            if (gmin > 0.10 && std::max(g1, g2) <= max_slope_tan * 1.25)
              ramp_descent_tan = gmin;
          }
        }
      }
      int gap_cells = 0;
      for (int k = 1; k * step_d <= limit; ++k) {
        const int u = x + k * dx, v = y + k * dy;
        if (u < 0 || u >= nx || v < 0 || v >= ny)
          break;
        const auto &c = cols[u * ny + v];
        if (c.has_body_obs || (c.has_overhead && !c.has_surface))
          break;
        if (!c.has_surface && !c.observed) {
          ++gap_cells;
          continue;
        }
        const double lower = height(c), drop = z - lower, dist = k * step_d;
        if (drop <= 0 || drop < cfg.max_drop_height)
          break;
        // Below the reliable multi-voxel grade regime, reject 1-voxel floor
        // noise unless max_drop_height == 0 explicitly requests two-terrace
        // small-step detection.
        if (any_step && (drop < 2 * dz || drop < dist * cfg.drop_slope_tan) &&
            dist <= cfg.drop_lookahead_dist) {
          const auto level = [&](int a, int b, double ref) {
            if (a < 0 || b < 0 || a >= nx || b >= ny)
              return false;
            const auto &p = cols[a * ny + b];
            return (p.has_surface || p.observed) && !p.has_body_obs &&
                   std::abs(height(p) - ref) < drop * .3;
          };
          if (level(x - dx, y - dy, z) && level(u + dx, v + dy, lower)) {
            int support = 0;
            for (int j : {-2, -1, 1, 2})
              if (level(x - j * dy, y + j * dx, z) &&
                  level(u - j * dy, v + j * dx, lower))
                ++support;
            if (support >= 3)
              return true;
          }
          if (drop < 2 * dz)
            break;
        } else if (drop < 2 * dz) {
          break;
        }
        const bool direct = dist <= cfg.drop_lookahead_dist &&
                            drop >= dist * cfg.drop_slope_tan;
        // Similar triangles: the ray grazing the lip meets the lower
        // plane after along * drop / above. Reject sparse scan gaps on a
        // continuous navigable ramp where backward grade already explains drop.
        bool occluded = false;
        if (outward && k >= 3 && gap_cells >= 2) {
          const double residual_drop = drop - ramp_descent_tan * dist;
          const double visible = dist - along * drop / above;
          occluded = residual_drop >= cfg.max_drop_height &&
                     visible >= -res - along * dz / above &&
                     visible <= cfg.drop_lookahead_dist &&
                     drop >= std::max(0.0, visible) * cfg.drop_slope_tan;
        }
        if ((direct || occluded) && lowerPatch(u, v, lower)) {
          if (++votes >= 2 || occluded)
            return true;
        }
        break;
      }
    }
  return false;
}
} // namespace

void classifySlopeDrop(int nx, int ny, int origin_gx, int origin_gy,
                       double resolution, double r_x, double r_y,
                       int slope_radius,
                       const std::vector<double> &nbr_dist_lut,
                       std::vector<ActiveColumn> &active_cols,
                       const TerrainConfig &cfg, SlopeDropScratch &scratch,
                       std::vector<SemanticType> &sem_grid,
                       const SensorOrigin &sensor) {
  if (nx <= 0 || ny <= 0) {
    return;
  }
  const int sr = std::max(1, slope_radius);
  const int slope_size = 2 * sr + 1;
  const size_t ny_sz = static_cast<size_t>(ny);
  const size_t total = static_cast<size_t>(nx) * ny_sz;
  if (active_cols.size() < total ||
      nbr_dist_lut.size() <
          static_cast<size_t>(slope_size) * static_cast<size_t>(slope_size)) {
    return;
  }

  scratch.z_smooth.resize(total);
  scratch.z_smooth_valid.resize(total);
  std::memset(scratch.z_smooth_valid.data(), 0, total);
  scratch.denoise_buf.resize(total);
  sem_grid.assign(total, SemanticType::UNKNOWN);

  const double terrain_max_r_sq =
      cfg.terrain_analysis_max_range * cfg.terrain_analysis_max_range;
  const double max_slope_tan = std::tan(cfg.max_slope_deg * M_PI / 180.0);
  const double z_quantum = cfg.resolution_z > 0 ? cfg.resolution_z : resolution;
  const double soft_start_deg =
      std::clamp(cfg.soft_slope_start_deg, 0.5, cfg.max_slope_deg - 0.5);
  const double soft_start_tan = std::tan(soft_start_deg * M_PI / 180.0);
  const double inv_soft_span =
      1.0 / std::max(1e-4, max_slope_tan - soft_start_tan);
  const int soft_max_cost = std::clamp(cfg.soft_slope_max_cost, 1, 99);
  const bool emit_soft_cost = cfg.enable_soft_slope_cost;

  const double self_r_sq = cfg.self_filter_radius * cfg.self_filter_radius;

  // Resolution-independent thresholds (works seamlessly at 2.5cm and 5cm).
  const double step_max_dist = std::max(0.115, 2.25 * resolution);
  const int min_fit_cnt =
      std::max(6, static_cast<int>(std::round(0.28 * slope_size * slope_size)));
  const double patch_width = 2.0 * static_cast<double>(sr) * resolution;
  // The measured surface is rounded up to one of 16 height bins. Near
  // the slope limit, allow one bin across a well-supported planar fit.
  const double height_bin = z_quantum / 16.0;
  const double fit_tolerance = height_bin / patch_width;
  // Separate vertical span thresholds:
  // - Lethal STEEP_SLOPE requires a genuine multi-voxel elevation
  //   span (~0.097m @ 5cm) so 1-voxel LiDAR floor quantization noise (0.05m)
  //   can never trigger false lethal walls inside narrow tunnels.
  // - Non-lethal soft slope cost uses a lower span (~0.051m) to smoothly score
  //   navigable 12..22 deg ramps.
  const double min_patch_span_steep =
      std::min(0.12, std::max(0.085, patch_width * max_slope_tan * 0.80));
  const double min_patch_span_soft =
      std::min(min_patch_span_steep,
               std::max(0.04, patch_width * soft_start_tan * 0.80));
  const double fit_slope_guard = std::max(max_slope_tan * 1.5, 0.75);

  // Pass 1: Gaussian 3x3 edge-preserving smoothing (center=4, axial=2, diag=1)
  // on real observed active surfaces.  Reduces 5cm Z-quantization staircase
  // ripple on diagonal ramps while keeping sharp step edges intact.
  static constexpr double kGaussW[3][3] = {
      {1.0, 2.0, 1.0}, {2.0, 4.0, 2.0}, {1.0, 2.0, 1.0}};

  auto smoothRows = [&](int x_begin, int x_end) {
    for (int ix = x_begin; ix < x_end; ++ix) {
      const size_t row_off = static_cast<size_t>(ix) * ny_sz;
      for (int iy = 0; iy < ny; ++iy) {
        const size_t idx = row_off + static_cast<size_t>(iy);
        const ActiveColumn &ac = active_cols[idx];
        if (!ac.has_surface || ac.has_body_obs) {
          continue;
        }
        const double z0 = static_cast<double>(ac.surface_z);
        double sum_wz = 0.0;
        double sum_w = 0.0;
        int cnt = 0;
        for (int dx = -1; dx <= 1; ++dx) {
          const int nix = ix + dx;
          if (nix < 0 || nix >= nx) {
            continue;
          }
          const size_t nrow = static_cast<size_t>(nix) * ny_sz;
          for (int dy = -1; dy <= 1; ++dy) {
            const int niy = iy + dy;
            if (niy < 0 || niy >= ny) {
              continue;
            }
            const ActiveColumn &nac =
                active_cols[nrow + static_cast<size_t>(niy)];
            if (nac.has_surface && !nac.has_body_obs) {
              const double nz_v = static_cast<double>(nac.surface_z);
              if (std::abs(nz_v - z0) <= cfg.step_height_thresh) {
                const double w = kGaussW[dx + 1][dy + 1];
                sum_wz += w * nz_v;
                sum_w += w;
                ++cnt;
              }
            }
          }
        }
        if (cnt >= 3 && sum_w > 0.0) {
          scratch.z_smooth[idx] = sum_wz / sum_w;
          scratch.z_smooth_valid[idx] = 1;
        }
      }
    }
  };

#ifdef ROG_TERRAIN_USE_TBB
  if (cfg.enable_parallel && nx >= 64) {
    tbb::parallel_for(tbb::blocked_range<int>(0, nx, 16),
                      [&](const tbb::blocked_range<int> &r) {
                        smoothRows(r.begin(), r.end());
                      });
  } else
#endif
  {
    smoothRows(0, nx);
  }

  std::vector<Patch> patches;
  if (cfg.sparse_beam_evidence)
    patches =
        segmentGround(nx, ny, resolution, z_quantum, cfg, active_cols, scratch);

  // Pass 2: 8-direction cross-shadow drop-off + adaptive plane-fit slope +
  // continuous soft traversal cost (1..soft_slope_max_cost).
  std::atomic<bool> any_steep{false};
  std::atomic<bool> any_dropoff{false};

  const auto consistentWithSlopeLimit = [&](int ix, int iy, double center_z,
                                            double gx, double gy,
                                            double slope_tan) {
    // Test whether a plane at the configured limit could have
    // produced these quantized hits. Extend along the dominant
    // axis only while the same smooth surface continues.
    const bool along_x = std::abs(gx) >= std::abs(gy);
    const double rise =
        (along_x ? gx : gy) * resolution * max_slope_tan / slope_tan;
    double low = center_z, high = center_z;
    for (int sign : {-1, 1}) {
      for (int k = 1; k <= 2 * sr; ++k) {
        const int delta = sign * k;
        const int x = ix + (along_x ? delta : 0),
                  y = iy + (along_x ? 0 : delta);
        if (x < 0 || x >= nx || y < 0 || y >= ny)
          break;
        const size_t j = static_cast<size_t>(x) * ny_sz + y;
        if (!scratch.z_smooth_valid[j])
          break;
        const double intercept = active_cols[j].surface_z - delta * rise;
        if (k > sr && std::abs(intercept - center_z) >
                          height_bin + k * resolution * fit_tolerance)
          break;
        low = std::min(low, intercept);
        high = std::max(high, intercept);
      }
    }
    return high - low <= height_bin + 1e-6;
  };

  struct RampPlane {
    float gx{}, gy{}, z{};
  };
  std::vector<RampPlane> planes(cfg.sparse_beam_evidence ? total : 0);

  auto classifyRows = [&](int x_begin, int x_end) {
    bool local_steep = false;
    bool local_dropoff = false;
    for (int ix = x_begin; ix < x_end; ++ix) {
      const double wx =
          (static_cast<double>(origin_gx + ix) + 0.5) * resolution;
      const double rdx = wx - r_x;
      const double rdx_sq = rdx * rdx;
      const size_t row_off = static_cast<size_t>(ix) * ny_sz;
      for (int iy = 0; iy < ny; ++iy) {
        const size_t c_idx = row_off + static_cast<size_t>(iy);
        ActiveColumn &ac = active_cols[c_idx];
        if (!ac.valid && !ac.has_surface) {
          continue;
        }

        const double wy =
            (static_cast<double>(origin_gy + iy) + 0.5) * resolution;
        const double rdy = wy - r_y;
        const double r_dist_sq = rdx_sq + rdy * rdy;
        const bool inside_self = (r_dist_sq < self_r_sq);
        const bool within_terrain_range = (r_dist_sq <= terrain_max_r_sq);

        const bool has_surface = (ac.has_surface != 0);
        const bool has_body_obs = (!inside_self && ac.has_body_obs != 0);
        const bool has_overhead = (ac.has_overhead != 0);

        bool is_dropoff = false;
        bool is_steep_or_step = false;
        uint8_t soft_cost = 0;

        if (!inside_self && within_terrain_range && has_surface &&
            !has_body_obs && scratch.z_smooth_valid[c_idx]) {
          const double z_here = scratch.z_smooth[c_idx];

          is_dropoff = isDropEdge(ix, iy, nx, ny, resolution, wx, wy, cfg,
                                  active_cols, sensor);

          // 2b: Immediate step check + adaptive plane-fit slope.
          // Runs on real observed active surfaces even under overhead beams so
          // unnavigable >max_slope_deg slopes beneath arches are still caught,
          // while gentle navigable ramps (<max_slope_deg) remain
          // TUNNEL_OVERHEAD (with smooth soft slope cost in OccupancyGrid).
          if (!is_dropoff) {
            int step_votes = 0;
            int ledge_votes = 0;
            double sum_x = 0.0, sum_y = 0.0, sum_z = 0.0;
            double sum_xx = 0.0, sum_xy = 0.0, sum_yy = 0.0;
            double sum_xz = 0.0, sum_yz = 0.0, sum_zz = 0.0;
            double z_patch_min = z_here;
            double z_patch_max = z_here;
            int fit_cnt = 0;

            for (int dx = -sr; dx <= sr; ++dx) {
              const int nix = ix + dx;
              if (nix < 0 || nix >= nx) {
                continue;
              }
              const double ox = static_cast<double>(dx) * resolution;
              const int lut_row = (dx + sr) * slope_size;
              const size_t nrow_off = static_cast<size_t>(nix) * ny_sz;

              for (int dy = -sr; dy <= sr; ++dy) {
                const int niy = iy + dy;
                if (niy < 0 || niy >= ny) {
                  continue;
                }
                const size_t n_idx = nrow_off + static_cast<size_t>(niy);
                if (!scratch.z_smooth_valid[n_idx]) {
                  continue;
                }

                const double nz_val = scratch.z_smooth[n_idx];
                const double dz = nz_val - z_here;
                const double dist_xy =
                    nbr_dist_lut[static_cast<size_t>(lut_row + dy + sr)];

                if (dx != 0 || dy != 0) {
                  // Also mark the measured high side of an abrupt curb. Compare
                  // raw heights so smoothing cannot erase a short vertical
                  // face.
                  const double rise =
                      ac.surface_z - active_cols[n_idx].surface_z;
                  if (dist_xy <= step_max_dist &&
                      rise >= cfg.step_height_thresh &&
                      rise > dist_xy * max_slope_tan + z_quantum + 1e-4) {
                    ++ledge_votes;
                  }
                  if (dist_xy <= step_max_dist &&
                      dz >= cfg.step_height_thresh) {
                    ++step_votes;
                  }
                }

                const double fit_dz_limit =
                    std::max(cfg.step_height_thresh, dist_xy * fit_slope_guard);
                if (std::abs(dz) <= fit_dz_limit) {
                  const double oy = static_cast<double>(dy) * resolution;
                  sum_x += ox;
                  sum_y += oy;
                  sum_z += dz;
                  sum_xx += ox * ox;
                  sum_xy += ox * oy;
                  sum_yy += oy * oy;
                  sum_xz += ox * dz;
                  sum_yz += oy * dz;
                  sum_zz += dz * dz;
                  if (nz_val < z_patch_min) {
                    z_patch_min = nz_val;
                  }
                  if (nz_val > z_patch_max) {
                    z_patch_max = nz_val;
                  }
                  ++fit_cnt;
                }
              }
            }

            const double z_patch_span = z_patch_max - z_patch_min;
            const double req_span =
                emit_soft_cost ? min_patch_span_soft : min_patch_span_steep;
            if (step_votes >= 2 || ledge_votes >= 2) {
              is_steep_or_step = true;
            } else if (fit_cnt >= min_fit_cnt && z_patch_span >= req_span) {
              const double inv_n = 1.0 / static_cast<double>(fit_cnt);
              const double mx = sum_x * inv_n;
              const double my = sum_y * inv_n;
              const double mz = sum_z * inv_n;
              const double cxx = sum_xx - sum_x * mx;
              const double cxy = sum_xy - sum_x * my;
              const double cyy = sum_yy - sum_y * my;
              const double cxz = sum_xz - sum_x * mz;
              const double cyz = sum_yz - sum_y * mz;
              const double det = cxx * cyy - cxy * cxy;
              if (cxx > 1e-4 && cyy > 1e-4 && det > 1e-5) {
                double gx = (cyy * cxz - cxy * cyz) / det;
                double gy = (cxx * cyz - cxy * cxz) / det;
                double slope_tan = std::hypot(gx, gy);
                const double residual_sq =
                    sum_zz - sum_z * mz - gx * cxz - gy * cyz;
                const bool planar =
                    fit_cnt * 2 >= slope_size * slope_size &&
                    residual_sq <= fit_cnt * height_bin * height_bin;
                // Only noisy, densely sampled near-limit fits need a second
                // scale. Preserve sharp ledges, sparse fits and exact planes.
                if (cfg.sparse_beam_evidence && !planar && ac.from_real_layer &&
                    fit_cnt * 4 >= 3 * slope_size * slope_size &&
                    std::abs(slope_tan - max_slope_tan) * patch_width <
                        z_quantum &&
                    refineNormal(ix, iy, nx, ny, sr + 2, resolution, z_quantum,
                                 active_cols, scratch, gx, gy))
                  slope_tan = std::hypot(gx, gy);
                bool steep = slope_tan > max_slope_tan;
                if (steep && planar &&
                    slope_tan <= max_slope_tan + fit_tolerance) {
                  steep = !consistentWithSlopeLimit(ix, iy, ac.surface_z, gx,
                                                    gy, slope_tan);
                }
                // Shared 3x3 smoothing correlates adjacent samples. In a
                // partially observed patch, test the lower slope bound using
                // the weakest spatial direction of the centred normal matrix.
                // This is an uncertainty margin, not a calibrated probability.
                if (cfg.sparse_beam_evidence && steep &&
                    fit_cnt * 2 < slope_size * slope_size) {
                  const double lambda_max =
                      0.5 * (cxx + cyy + std::hypot(cxx - cyy, 2 * cxy));
                  const double variance =
                      std::max(0.0, residual_sq -
                                        fit_cnt * height_bin * height_bin) /
                      (fit_cnt - 3);
                  const double margin =
                      2 * std::sqrt(3 * variance * lambda_max / det);
                  steep = slope_tan > max_slope_tan + margin;
                }
                if (steep && z_patch_span >= min_patch_span_steep) {
                  is_steep_or_step = true;
                  // Only a measured, well-supported ramp may vote. The
                  // separate step and ledge paths never seed a plane.
                  if (!planes.empty() && ac.from_real_layer &&
                      fit_cnt * 2 >= slope_size * slope_size &&
                      residual_sq <= fit_cnt * z_quantum * z_quantum / 4) {
                    planes[c_idx] = {
                        static_cast<float>(gx), static_cast<float>(gy),
                        static_cast<float>(z_here + mz - gx * mx - gy * my)};
                  }
                } else if (emit_soft_cost && slope_tan > soft_start_tan) {
                  const double u = std::clamp(
                      (slope_tan - soft_start_tan) * inv_soft_span, 0.0, 1.0);
                  const double shaped = 0.35 * u + 0.65 * u * u;
                  const int mapped = static_cast<int>(
                      std::lround(1.0 + shaped * (soft_max_cost - 1)));
                  soft_cost = static_cast<uint8_t>(
                      std::clamp(mapped, 1, soft_max_cost));
                }
              }
            }
          }
        }

        ac.slope_cost = soft_cost;
        if (has_body_obs) {
          sem_grid[c_idx] = SemanticType::BODY_OBSTACLE;
        } else if (is_dropoff) {
          sem_grid[c_idx] = SemanticType::DROP_OFF;
          local_dropoff = true;
        } else if (is_steep_or_step) {
          sem_grid[c_idx] = SemanticType::STEEP_SLOPE;
          local_steep = true;
        } else if (has_overhead) {
          sem_grid[c_idx] = SemanticType::TUNNEL_OVERHEAD;
        } else if (has_surface) {
          sem_grid[c_idx] = SemanticType::SURFACE;
        }
      }
    }
    if (local_steep) {
      any_steep.store(true, std::memory_order_relaxed);
    }
    if (local_dropoff) {
      any_dropoff.store(true, std::memory_order_relaxed);
    }
  };

#ifdef ROG_TERRAIN_USE_TBB
  if (cfg.enable_parallel && nx >= 64) {
    tbb::parallel_for(tbb::blocked_range<int>(0, nx, 16),
                      [&](const tbb::blocked_range<int> &r) {
                        classifyRows(r.begin(), r.end());
                      });
  } else
#endif
  {
    classifyRows(0, nx);
  }

  // Pass 3: 1-pass morphological denoising on STEEP_SLOPE (>=2) & DROP_OFF
  // (>=2), skipped entirely when a class is absent and TBB-parallelized when
  // present.
  auto denoiseClass = [&](SemanticType target_sem, int min_nbrs) {
    auto fillMaskRows = [&](int x_begin, int x_end) {
      for (int ix = x_begin; ix < x_end; ++ix) {
        const size_t row_off = static_cast<size_t>(ix) * ny_sz;
        for (int iy = 0; iy < ny; ++iy) {
          const size_t idx = row_off + static_cast<size_t>(iy);
          scratch.denoise_buf[idx] = (sem_grid[idx] == target_sem) ? 1 : 0;
        }
      }
    };
    auto filterRows = [&](int x_begin, int x_end) {
      for (int ix = x_begin; ix < x_end; ++ix) {
        const size_t row_off = static_cast<size_t>(ix) * ny_sz;
        for (int iy = 0; iy < ny; ++iy) {
          const size_t idx = row_off + static_cast<size_t>(iy);
          const bool candidate = scratch.denoise_buf[idx];
          // Close one-cell breaks on the measured upper lip only. Read the
          // frozen candidate mask so no newly marked cell can spread.
          if (!candidate) {
            if (target_sem != SemanticType::DROP_OFF ||
                sem_grid[idx] != SemanticType::SURFACE ||
                !active_cols[idx].from_real_layer)
              continue;
            const double rx = (origin_gx + ix + .5) * resolution - r_x;
            const double ry = (origin_gy + iy + .5) * resolution - r_y;
            const double d2 = rx * rx + ry * ry;
            if (d2 < self_r_sq || d2 > terrain_max_r_sq)
              continue;
            // Only bridge a strict 1-cell break between two OPPOSITE lip cells
            // at matching height; never dilate arbitrary 2-neighbor specks.
            const double lip_tol =
                std::min(z_quantum, cfg.max_drop_height * .5);
            bool opposite_bridge = false;
            constexpr int kPairs[4][2] = {{1, 0}, {0, 1}, {1, 1}, {1, -1}};
            for (const auto &pr : kPairs) {
              const int ax = ix - pr[0], ay = iy - pr[1];
              const int bx = ix + pr[0], by = iy + pr[1];
              if (ax < 0 || ax >= nx || ay < 0 || ay >= ny || bx < 0 ||
                  bx >= nx || by < 0 || by >= ny)
                continue;
              const size_t ia = static_cast<size_t>(ax) * ny_sz + ay;
              const size_t ib = static_cast<size_t>(bx) * ny_sz + by;
              if (scratch.denoise_buf[ia] && scratch.denoise_buf[ib] &&
                  std::abs(active_cols[idx].surface_z -
                           active_cols[ia].surface_z) <= lip_tol &&
                  std::abs(active_cols[idx].surface_z -
                           active_cols[ib].surface_z) <= lip_tol) {
                opposite_bridge = true;
                break;
              }
            }
            if (opposite_bridge) {
              sem_grid[idx] = target_sem;
              active_cols[idx].slope_cost = 0;
            }
            continue;
          }
          const double lip_tolerance = z_quantum;
          int nbr_same = 0;
          for (int dx = -1; dx <= 1; ++dx) {
            const int nix = ix + dx;
            if (nix < 0 || nix >= nx) {
              continue;
            }
            const size_t nrow = static_cast<size_t>(nix) * ny_sz;
            for (int dy = -1; dy <= 1; ++dy) {
              if (dx == 0 && dy == 0) {
                continue;
              }
              const int niy = iy + dy;
              if (niy < 0 || niy >= ny) {
                continue;
              }
              const size_t j = nrow + static_cast<size_t>(niy);
              if (scratch.denoise_buf[j] &&
                  (target_sem != SemanticType::DROP_OFF ||
                   std::abs(active_cols[idx].surface_z -
                            active_cols[j].surface_z) <= lip_tolerance))
                ++nbr_same;
            }
          }
          if (nbr_same < min_nbrs) {
            sem_grid[idx] = active_cols[idx].has_overhead
                                ? SemanticType::TUNNEL_OVERHEAD
                                : SemanticType::SURFACE;
            active_cols[idx].slope_cost = 0;
          }
        }
      }
    };

#ifdef ROG_TERRAIN_USE_TBB
    if (cfg.enable_parallel && nx >= 64) {
      tbb::parallel_for(tbb::blocked_range<int>(0, nx, 16),
                        [&](const tbb::blocked_range<int> &r) {
                          fillMaskRows(r.begin(), r.end());
                        });
      tbb::parallel_for(tbb::blocked_range<int>(0, nx, 16),
                        [&](const tbb::blocked_range<int> &r) {
                          filterRows(r.begin(), r.end());
                        });
    } else
#endif
    {
      fillMaskRows(0, nx);
      filterRows(0, nx);
    }
  };

  if (any_steep.load(std::memory_order_relaxed)) {
    denoiseClass(SemanticType::STEEP_SLOPE, 2);
  }
  if (!planes.empty() && any_steep.load(std::memory_order_relaxed)) {
    // At ramp boundaries the centred fit includes the adjacent flat deck.
    // Reuse overlapping planes only inside their original fit windows.
    // No propagation from newly marked cells or across unmeasured space.
    auto &votes = scratch.denoise_buf;
    std::fill(votes.begin(), votes.end(), 0);
    for (size_t i = 0; i < total; ++i) {
      if (sem_grid[i] != SemanticType::STEEP_SLOPE)
        continue;
      const auto &p = planes[i];
      if (p.gx == 0 && p.gy == 0)
        continue;
      const int x = i / ny_sz, y = i % ny_sz;
      for (int dx = std::max(-x, -sr); dx <= std::min(sr, nx - 1 - x); ++dx)
        for (int dy = std::max(-y, -sr); dy <= std::min(sr, ny - 1 - y); ++dy) {
          const size_t j = static_cast<size_t>(x + dx) * ny_sz + y + dy;
          if (sem_grid[j] != SemanticType::SURFACE || votes[j] >= 3 ||
              !active_cols[j].from_real_layer || !scratch.z_smooth_valid[j])
            continue;
          const double rise = resolution * (dx * p.gx + dy * p.gy);
          if (std::abs(rise) > nbr_dist_lut[(dx + sr) * slope_size + dy + sr] *
                                   fit_slope_guard ||
              std::abs(rise) < resolution * max_slope_tan * .5 ||
              std::abs(active_cols[j].surface_z - p.z - rise) > z_quantum * .5)
            continue;
          // Verify the slope continues beyond the candidate, instead of
          // extrapolating the ramp onto a horizontal landing.
          const int direction = rise > 0 ? 1 : -1;
          const double dominant = std::max(std::abs(p.gx), std::abs(p.gy));
          const int sx = direction * std::lround(p.gx / dominant);
          const int sy = direction * std::lround(p.gy / dominant);
          const int ax = x + dx + sx, ay = y + dy + sy;
          if (ax < 0 || ax >= nx || ay < 0 || ay >= ny)
            continue;
          const size_t ahead = static_cast<size_t>(ax) * ny_sz + ay;
          if (!scratch.z_smooth_valid[ahead] ||
              !active_cols[ahead].from_real_layer)
            continue;
          const double continuation =
              direction * (scratch.z_smooth[ahead] - scratch.z_smooth[j]);
          if (continuation < .5 * resolution * max_slope_tan ||
              continuation >= cfg.step_height_thresh)
            continue;
          const int steps = std::max(std::abs(dx), std::abs(dy));
          bool connected = true;
          for (int k = 1; k < steps; ++k) {
            const double t = static_cast<double>(k) / steps;
            const size_t mid =
                static_cast<size_t>(x + std::lround(dx * t)) * ny_sz +
                (y + std::lround(dy * t));
            if (!scratch.z_smooth_valid[mid] ||
                !active_cols[mid].from_real_layer ||
                std::abs(scratch.z_smooth[mid] - p.z - t * rise) > z_quantum) {
              connected = false;
              break;
            }
          }
          if (!connected)
            continue;
          const double rx = (origin_gx + x + dx + .5) * resolution - r_x;
          const double ry = (origin_gy + y + dy + .5) * resolution - r_y;
          const double d2 = rx * rx + ry * ry;
          if (d2 >= self_r_sq && d2 <= terrain_max_r_sq)
            ++votes[j];
        }
    }
    for (size_t i = 0; i < total; ++i)
      if (votes[i] >= 3) {
        sem_grid[i] = SemanticType::STEEP_SLOPE;
        active_cols[i].slope_cost = 0;
      }
  }
  if (any_dropoff.load(std::memory_order_relaxed)) {
    denoiseClass(SemanticType::DROP_OFF, 2);
  }
  // Raw heights remain authoritative for ledges, drops and collisions.
  // A short deadband prevents a retained voxel from becoming a new sample
  // just because its neighbours changed. Do not carry history across layers.
  auto &previous = scratch.previous_ground;
  if (patches.empty()) {
    previous.clear();
    return;
  }
  estimateGround(nx, ny, resolution, z_quantum, cfg.step_height_thresh,
                 active_cols, sem_grid, patches);
  const int dx = origin_gx - scratch.previous_x;
  const int dy = origin_gy - scratch.previous_y;
  if (previous.size() == total && scratch.previous_variance.size() == total) {
    for (int ix = 0; ix < nx; ++ix) {
      if (ix + dx < 0 || ix + dx >= nx)
        continue;
      for (int iy = 0; iy < ny; ++iy) {
        const size_t i = ix * ny_sz + iy;
        if (iy + dy < 0 || iy + dy >= ny ||
            sem_grid[i] != SemanticType::SURFACE ||
            !active_cols[i].from_real_layer || active_cols[i].has_overhead)
          continue;
        const float prior = previous[(ix + dx) * ny_sz + (iy + dy)];
        const float raw = active_cols[i].surface_z;
        if (!std::isfinite(prior) || std::abs(raw - prior) > .5 * z_quantum)
          continue;
        auto &p = patches[i];
        if (p.reliable) {
          const double process = height_bin * height_bin;
          const double prior_var =
              scratch.previous_variance[(ix + dx) * ny_sz + iy + dy] + process;
          const double gain =
              std::clamp(prior_var / (prior_var + p.variance), .15, .40);
          p.height = std::abs(p.height - prior) < 2 * height_bin
                         ? prior
                         : float(prior + gain * (p.height - prior));
          p.variance = float((1 - gain) * prior_var);
        } else if (std::abs(raw - prior) <= 2 * height_bin) {
          active_cols[i].surface_z = prior;
        }
      }
    }
  }
  previous.assign(total, std::numeric_limits<float>::quiet_NaN());
  scratch.previous_variance.assign(total, float(height_bin * height_bin));
  scratch.previous_x = origin_gx;
  scratch.previous_y = origin_gy;
  for (size_t i = 0; i < total; ++i) {
    auto &a = active_cols[i];
    if (sem_grid[i] != SemanticType::SURFACE || !a.from_real_layer ||
        a.has_overhead)
      continue;
    if (patches[i].reliable) {
      a.surface_z = patches[i].height;
      scratch.previous_variance[i] = patches[i].variance;
    }
    previous[i] = a.surface_z;
  }
}

} // namespace semantics
} // namespace rog_terrain_perception
