#ifndef ROG_TERRAIN_PERCEPTION__SEMANTICS__COMPONENT_GROUPING_HPP_
#define ROG_TERRAIN_PERCEPTION__SEMANTICS__COMPONENT_GROUPING_HPP_

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace rog_terrain_perception {
namespace semantics {

// Common 8-neighbour component grouping for per-column candidate heights.
// NaN marks a non-candidate column.  Both the free-space overhead pass and
// the cross-view memory pass use the same connectivity/tolerance rules; keep
// them in one place so the two stages cannot drift apart.
template <typename Fn>
void forEachCandidateComponent(const std::vector<double> &candidate_bottom,
                               int nx, int ny, double z_tolerance, Fn &&fn) {
  if (nx <= 0 || ny <= 0 ||
      candidate_bottom.size() <
          static_cast<size_t>(nx) * static_cast<size_t>(ny)) {
    return;
  }
  const size_t total = candidate_bottom.size();
  std::vector<uint8_t> visited(total, 0);
  std::vector<int> component;
  std::vector<int> queue;
  for (size_t seed = 0; seed < total; ++seed) {
    if (visited[seed] || std::isnan(candidate_bottom[seed])) {
      continue;
    }
    component.clear();
    queue.clear();
    visited[seed] = 1;
    queue.push_back(static_cast<int>(seed));
    for (size_t qi = 0; qi < queue.size(); ++qi) {
      const int cur = queue[qi];
      component.push_back(cur);
      const int ix = cur / ny;
      const int iy = cur % ny;
      const double zc = candidate_bottom[static_cast<size_t>(cur)];
      for (int dx = -1; dx <= 1; ++dx) {
        const int nx_i = ix + dx;
        if (nx_i < 0 || nx_i >= nx) {
          continue;
        }
        for (int dy = -1; dy <= 1; ++dy) {
          if (dx == 0 && dy == 0) {
            continue;
          }
          const int ny_i = iy + dy;
          if (ny_i < 0 || ny_i >= ny) {
            continue;
          }
          const int nidx = nx_i * ny + ny_i;
          if (visited[static_cast<size_t>(nidx)] ||
              std::isnan(candidate_bottom[static_cast<size_t>(nidx)])) {
            continue;
          }
          if (std::abs(candidate_bottom[static_cast<size_t>(nidx)] - zc) >
              z_tolerance) {
            continue;
          }
          visited[static_cast<size_t>(nidx)] = 1;
          queue.push_back(nidx);
        }
      }
    }
    fn(component);
  }
}

} // namespace semantics
} // namespace rog_terrain_perception

#endif // ROG_TERRAIN_PERCEPTION__SEMANTICS__COMPONENT_GROUPING_HPP_
