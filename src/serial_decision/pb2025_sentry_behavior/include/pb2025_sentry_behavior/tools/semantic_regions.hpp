#ifndef PB2025_SENTRY_BEHAVIOR__SEMANTIC_REGIONS_HPP_
#define PB2025_SENTRY_BEHAVIOR__SEMANTIC_REGIONS_HPP_

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace pb2025_sentry_behavior
{
// 语义地图
class SemanticRegions
{
public:
  using Point = std::pair<double, double>;
  struct Region
  {
    std::string id;
    std::vector<Point> points;
  };

  bool load(
    const std::string & path, const std::vector<std::string> & selected, std::string & error);
  bool contains(
    double x, double y, double minimum_boundary_distance = 0.0, double outside_margin = 0.0) const;
  bool intersectsPath(Point start, const std::vector<Point> & path, double lookahead) const;
  const std::vector<Region> & regions() const { return regions_; }

private:
  std::vector<Region> regions_;
};

// 从yaml中加载语义地图并返回bool
inline bool SemanticRegions::load(
  const std::string & path, const std::vector<std::string> & selected, std::string & error)
{
  // clear()函数清空std::vector容器中所有的元素，使容器变空
  regions_.clear();
  try {
    const std::set<std::string> wanted(selected.begin(), selected.end());

    if (path.empty() || wanted.empty() || wanted.size() != selected.size()) {
      throw std::runtime_error("semantic map and distinct region IDs are required");
    }

    std::set<std::string> found;

    std::vector<Region> selected_regions;

    // 匿名函数逻辑：传入yaml中的id和点坐标进行多边形的存储
    auto add = [&](const std::string & id, std::vector<std::pair<double, double>> points) {
      if (!wanted.count(id)) return;

      if (!found.insert(id).second || points.size() < 3) {
        throw std::runtime_error("duplicate ID or invalid polygon: " + id);
      }
      for (const auto & p : points) {
        if (!std::isfinite(p.first) || !std::isfinite(p.second)) {
          throw std::runtime_error("non-finite point in region: " + id);
        }
      }

      double twice_area = 0;

      // 面积计算公式，检测是否是有效的多边形
      for (size_t i = 0; i < points.size(); ++i) {
        const auto & a = points[i];

        const auto & b = points[(i + 1) % points.size()];
        twice_area += a.first * b.second - b.first * a.second;
      }
      if (std::abs(twice_area) < 1e-9) throw std::runtime_error("zero-area polygon: " + id);

      // 存入多边形，右值引用减少复制产生的开销
      selected_regions.push_back({id, std::move(points)});
    };

    // 检测是否是yaml文件类型
    const auto extension = std::filesystem::path(path).extension().string();

    if (extension != ".yaml" && extension != ".yml") {
      throw std::runtime_error("semantic map must be a YAML file");
    }

    // 从yaml文件中提取regions键
    const auto regions = YAML::LoadFile(path)["regions"];

    if (!regions || !regions.IsSequence()) {
      throw std::runtime_error("missing regions list");
    }

    for (const auto & region : regions) {
      // 提取regions键下的id键，类型std::string
      const auto id = region["id"].as<std::string>();

      if (!wanted.count(id)) {
        continue;
      }
      if (region["frame_id"].as<std::string>() != "map" || !region["points"].IsSequence()) {
        throw std::runtime_error("region must have map frame and points: " + id);
      }

      std::vector<std::pair<double, double>> points;

      for (const auto & point : region["points"]) {
        points.emplace_back(point["x"].as<double>(), point["y"].as<double>());
      }

      // 从yaml中对相关id，点进行解析并调用add匿名函数进行存入多边形
      add(id, std::move(points));
    }
    if (found != wanted) throw std::runtime_error("selected region ID not found");

    // 作为成员变量进行存储
    regions_ = std::move(selected_regions);

    // 清空字符串所有的字符，使字符串长度变成0
    error.clear();

    return true;
  } catch (const std::exception & ex) {
    error = ex.what();

    return false;
  }
}

// 射线法判定区域（带有边界情况的检验，将边界情况作为区域内）
inline bool SemanticRegions::contains(
  double x, double y, double minimum_boundary_distance, double outside_margin) const
{
  // 防御性编程，基本上都是检测值需要有效
  if (
    !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(minimum_boundary_distance) ||
    minimum_boundary_distance < 0.0 || !std::isfinite(outside_margin) || outside_margin < 0.0) {
    return false;
  }

  const double minimum_distance_squared = minimum_boundary_distance * minimum_boundary_distance;

  for (const auto & region : regions_) {
    const auto & polygon = region.points;
    bool inside = false;
    bool on_boundary = false;
    // 初始化，防御性编程，double类型的正无穷大
    double nearest_boundary_squared = std::numeric_limits<double>::infinity();

    for (size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
      const auto & a = polygon[j];
      const auto & b = polygon[i];

      // dx = xi - xj , dy = yi - yj
      const double dx = b.first - a.first, dy = b.second - a.second;
      const double length_squared = dx * dx + dy * dy;
      // (x - dx + y - dy) / dx * dx + dy * dy向量内积
      const double projection =
        length_squared > 0.0
          ? std::clamp(((x - a.first) * dx + (y - a.second) * dy) / length_squared, 0.0, 1.0)
          : 0.0;
      const double nearest_x = a.first + projection * dx;
      const double nearest_y = a.second + projection * dy;
      const double offset_x = x - nearest_x;
      const double offset_y = y - nearest_y;
      // 点到边的最小距离，即作垂线
      nearest_boundary_squared =
        std::min(nearest_boundary_squared, offset_x * offset_x + offset_y * offset_y);

      if (offset_x * offset_x + offset_y * offset_y <= 1e-18) on_boundary = true;

      // 射线法求点是否在多边形区域内
      // x < x交点
      if ((a.second > y) != (b.second > y) && x < dx * (y - a.second) / dy + a.first) {
        inside = !inside;
      }
    }

    inside = inside || on_boundary;
    if (inside && nearest_boundary_squared >= minimum_distance_squared) return true;
    // 膨胀安全区域，即中心不在区域内但是机器人最大圆已经进入/退出
    if (
      !inside && outside_margin > 0.0 &&
      nearest_boundary_squared <= outside_margin * outside_margin) {
      return true;
    }
  }
  return false;
}

inline bool SemanticRegions::intersectsPath(
  Point start, const std::vector<Point> & path, double lookahead) const
{
  // 如果车已经进入多边形区域，直接返回true
  if (contains(start.first, start.second)) return true;

  // 判断路径和多边形区域是否相交
  // 返回是否相交，非0即相交
  const auto cross = [](Point first, Point second) {
    return first.first * second.second - first.second * second.first;
  };

  for (const auto & point : path) {
    if (lookahead <= 0.0) break;

    const Point direction{point.first - start.first, point.second - start.second};

    const double length = std::hypot(direction.first, direction.second);

    if (length <= 1e-9) continue;

    const double limit = std::min(1.0, lookahead / length);

    const Point end{start.first + direction.first * limit, start.second + direction.second * limit};

    if (contains(end.first, end.second)) return true;

    for (const auto & region : regions_) {
      const auto & polygon = region.points;
      for (size_t index = 0; index < polygon.size(); ++index) {
        const auto & edge_start = polygon[index];

        const auto & edge_end = polygon[(index + 1) % polygon.size()];

        const Point edge{edge_end.first - edge_start.first, edge_end.second - edge_start.second};

        const Point offset{edge_start.first - start.first, edge_start.second - start.second};

        const double determinant = cross(direction, edge);

        if (std::abs(determinant) <= 1e-12) {
          if (std::abs(cross(offset, direction)) <= 1e-12) {
            const double projection =
              (offset.first * direction.first + offset.second * direction.second) /
              (length * length);

            if (projection >= 0.0 && projection <= limit) return true;
          }
          continue;
        }

        // 克拉默法则求交点相关比例
        const double along_path = cross(offset, edge) / determinant;

        const double along_edge = cross(offset, direction) / determinant;

        // 交点在线段内则返回true
        if (along_path >= 0.0 && along_path <= limit && along_edge >= 0.0 && along_edge <= 1.0) {
          return true;
        }
      }
    }

    // 每进行一次路径的向前检查（折线）是否相交，就减去相关的一小段折线
    // 直到lookahead变成0就直接表示没有相交，直接跳过循环返回false
    lookahead -= length;
    // 起始点变成减去后的第一个点
    start = point;
  }
  return false;
}
}  // namespace pb2025_sentry_behavior

#endif  // PB2025_SENTRY_BEHAVIOR__SEMANTIC_REGIONS_HPP_
