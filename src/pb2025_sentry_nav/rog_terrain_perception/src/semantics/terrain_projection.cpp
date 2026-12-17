#include "rog_terrain_perception/semantics/terrain_projection.hpp"

#include <algorithm>
#include <cstring>

namespace rog_terrain_perception
{
namespace semantics
{

namespace {
inline int wrapCoord(int v, int n)
{
  const int r = v % n;
  return r < 0 ? r + n : r;
}
}  // namespace

void projectTerrain(const TerrainProjectionContext & ctx)
{
  if (!ctx.cols || !ctx.active_obs_grid || !ctx.obs_sem || !ctx.obs_z ||
    !ctx.ov_active || !ctx.ov_z || !ctx.terrain_grid || !ctx.ground_pts ||
    !ctx.obs_pts || !ctx.overhead_pts || !ctx.debug_pts) {
    return;
  }
  const int nx = ctx.nx;
  const int ny = ctx.ny;
  const int origin_gx = ctx.origin_gx;
  const int origin_gy = ctx.origin_gy;
  const double resolution = ctx.resolution;
  const double r_x = ctx.robot_x;
  const double r_y = ctx.robot_y;
  const double r_z = ctx.robot_z;
  const size_t ny_sz = static_cast<size_t>(ny);
  const double self_r_sq = ctx.self_filter_radius * ctx.self_filter_radius;
  const bool pub_ground = ctx.pub_ground;
  const bool pub_overhead = ctx.pub_overhead;
  const bool pub_debug = ctx.pub_debug;
  const auto & cols = *ctx.cols;
  const auto & active_obs_grid = *ctx.active_obs_grid;
  const auto & obs_sem = *ctx.obs_sem;
  const auto & obs_z = *ctx.obs_z;
  const auto & ov_active = *ctx.ov_active;
  const auto & ov_z = *ctx.ov_z;
  auto & terrain_grid = *ctx.terrain_grid;
  auto & ground_pts = *ctx.ground_pts;
  auto & obs_pts = *ctx.obs_pts;
  auto & overhead_pts = *ctx.overhead_pts;
  auto & debug_pts = *ctx.debug_pts;
  std::fill(terrain_grid.begin(), terrain_grid.end(), -1);
  ground_pts.clear();
  obs_pts.clear();
  overhead_pts.clear();
  debug_pts.clear();
    // Stage 4b: Emit OccupancyGrid & PointCloud2 buffers with post-hysteresis
    // isolated-speck suppression (>= 1 active 8-neighbor required for lethal).
    std::fill(terrain_grid.begin(), terrain_grid.end(), -1);
    ground_pts.clear();
    obs_pts.clear();
    overhead_pts.clear();
    debug_pts.clear();

    for (int ix = 0; ix < nx; ++ix) {
      const int gx = origin_gx + ix;
      const int wx_idx = wrapCoord(gx, nx);
      const double cell_wx = (static_cast<double>(gx) + 0.5) * resolution;
      const size_t row_off = static_cast<size_t>(ix) * ny_sz;
      const size_t ring_row_off = static_cast<size_t>(wx_idx) * ny_sz;

      for (int iy = 0; iy < ny; ++iy) {
        const int gy = origin_gy + iy;
        const int wy_idx = wrapCoord(gy, ny);
        const double cell_wy = (static_cast<double>(gy) + 0.5) * resolution;
        const size_t c_idx = row_off + static_cast<size_t>(iy);
        const size_t r_cidx = ring_row_off + static_cast<size_t>(wy_idx);

        bool confirmed_lethal = (active_obs_grid[c_idx] != 0);
        // Explicit self-robot mask in Stage 4b (guarantees 0 self-robot leaks)
        const double rdx_b = cell_wx - r_x;
        const double rdy_b = cell_wy - r_y;
        if (rdx_b * rdx_b + rdy_b * rdy_b < self_r_sq) {
          confirmed_lethal = false;
        }
        if (confirmed_lethal) {
          // Post-hysteresis 8-neighbor speck filter: require >= 1 active
          // 8-neighbor (kills lone 1-cell noise specks while preserving sparse
          // boxes, thin wall edges, and steps; 2-frame Schmitt trigger already
          // blocks 1-frame transient noise).
          int active_nbr_cnt = 0;
          for (int dx = -1; dx <= 1 && active_nbr_cnt < 1; ++dx) {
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
              if (active_obs_grid[nrow + static_cast<size_t>(niy)] != 0) {
                active_nbr_cnt++;
                break;
              }
            }
          }
          if (active_nbr_cnt < 1) {
            confirmed_lethal = false;
          }
        }

        const ColInfo &ci = cols[c_idx];
        const bool confirmed_overhead =
            (!confirmed_lethal && ov_active[r_cidx] != 0);

        SemanticType vis_sem = SemanticType::UNKNOWN;
        float z_vis = static_cast<float>(r_z + 0.03);

        if (confirmed_lethal) {
          // ROS OccupancyGrid row-major layout: data[iy * width + ix]
          terrain_grid[static_cast<size_t>(iy) * static_cast<size_t>(nx) +
                            static_cast<size_t>(ix)] = 100;
          const double oz = static_cast<double>(obs_z[r_cidx]);
          obs_pts.emplace_back(cell_wx, cell_wy, oz);

          const SemanticType latched =
              static_cast<SemanticType>(obs_sem[r_cidx]);
          vis_sem = (latched == SemanticType::BODY_OBSTACLE ||
                     latched == SemanticType::DROP_OFF ||
                     latched == SemanticType::STEEP_SLOPE)
                        ? latched
                        : SemanticType::BODY_OBSTACLE;
          z_vis = static_cast<float>(oz + 0.03);
        } else if (confirmed_overhead) {
          const double ovz = static_cast<double>(ov_z[r_cidx]);
          if (pub_overhead) {
            overhead_pts.emplace_back(cell_wx, cell_wy, ovz);
          }
          if (ci.valid && ci.has_surface && pub_ground) {
            ground_pts.emplace_back(ci.wx, ci.wy, ci.z_surf);
          }
          vis_sem = SemanticType::TUNNEL_OVERHEAD;
          z_vis = static_cast<float>(ovz);
        } else if (ci.valid && ci.has_surface) {
          if (pub_ground) {
            ground_pts.emplace_back(ci.wx, ci.wy, ci.z_surf);
          }
          vis_sem = SemanticType::SURFACE;
          z_vis = static_cast<float>(ci.z_surf + 0.03);
        }

        if (pub_debug && vis_sem != SemanticType::UNKNOWN) {
          uint8_t r = 0, g = 0, b = 0;
          switch (vis_sem) {
          case SemanticType::SURFACE:
            r = 40;
            g = 220;
            b = 40;
            break;
          case SemanticType::BODY_OBSTACLE:
            r = 240;
            g = 40;
            b = 40;
            break;
          case SemanticType::STEEP_SLOPE:
            r = 255;
            g = 90;
            b = 0;
            break;
          case SemanticType::TUNNEL_OVERHEAD:
            r = 40;
            g = 140;
            b = 255;
            break;
          case SemanticType::DROP_OFF:
            r = 255;
            g = 220;
            b = 0;
            break;
          default:
            break;
          }
          const uint32_t rgb_u32 = (static_cast<uint32_t>(r) << 16) |
                                   (static_cast<uint32_t>(g) << 8) |
                                   static_cast<uint32_t>(b);
          float rgb_f;
          std::memcpy(&rgb_f, &rgb_u32, sizeof(float));
          debug_pts.push_back({static_cast<float>(cell_wx),
                                    static_cast<float>(cell_wy), z_vis, rgb_f});
        }
      }
    }

}

}  // namespace semantics
}  // namespace rog_terrain_perception
