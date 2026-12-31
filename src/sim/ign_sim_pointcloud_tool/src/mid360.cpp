#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

#include "ign_sim_pointcloud_tool/point_cloud_converter.hpp"

namespace ign_sim_pointcloud_tool
{
// Gazebo Fortress gpu_lidar emits a row-major range image, starting at
// azimuth 0 and elevation -7 deg. Select measured rays, never blend depths.
void PointCloudConverter::sampleMid360(const sensor_msgs::msg::PointCloud2 & cloud)
{
  const auto w = cloud.width;
  const auto h = cloud.height;
  if (
    w < 2 || h < 2 || cloud.point_step < 12 || cloud.is_bigendian ||
    cloud.row_step < size_t(w) * cloud.point_step ||
    cloud.data.size() < size_t(h) * cloud.row_step || cloud.fields.size() < 3) {
    RCLCPP_ERROR_ONCE(get_logger(), "Expected organized Gazebo cloud, got %ux%u", w, h);
    return;
  }
  for (unsigned i = 0; i < 3; ++i) {
    const auto & f = cloud.fields[i];
    if (f.offset != 4 * i || f.datatype != f.FLOAT32 || f.name != std::string(1, "xyz"[i])) {
      RCLCPP_ERROR_ONCE(get_logger(), "Unexpected Gazebo XYZ layout");
      return;
    }
  }
  const uint64_t ns = rclcpp::Time(cloud.header.stamp).nanoseconds();
  const int frequency = hz_ * slices_;
  auto & out = packet_;
  const auto publish_packet = [&]() {
    if (!packet_sent_ && out.points.size() > 1) {
      out.point_num = out.points.size();
      mid_pub_->publish(out);
      packet_sent_ = true;
    }
  };
  // Bin by simulation time. A missed GPU slice must not shift every
  // subsequent scan or cause a burst of stale points after a reset.
  const uint64_t period = 1000000000ULL / hz_;
  const uint64_t elapsed = ns - last_ns_;
  const bool reset =
    ns <= last_ns_ || elapsed > period || out.header.frame_id != cloud.header.frame_id;
  if (reset || ns / period != last_ns_ / period) {
    if (!reset) publish_packet();
    packet_sent_ = false;
    out.points.clear();
    packet_rays_ = 0;
    out.header = cloud.header;
    out.timebase = ns;
    out.points.reserve(rate_ / hz_);
  }
  last_ns_ = ns;
  // Gazebo rounds sensor deadlines to physics ticks. Cap even a window
  // containing an extra depth snapshot at the nominal firing budget.
  const int count = std::min(rate_ / frequency, rate_ / hz_ - packet_rays_);
  if (count <= 0) return;
  packet_rays_ += count;
  const double max_range = reflectivity_ == 80 ? 70.0 : 40.0;
  std::vector<bool> used(size_t(w) * h);
  // Approximate four-channel rosette. Phase follows simulation time even
  // on dropped frames or node restarts. Not a factory firing table.
  const double tau = 2.0 * M_PI;
  for (int i = 0; i < count; ++i) {
    const int line = i % 4;
    const double t = ns * 1e-9 + double(i) / rate_;
    const double phase = line * tau / 4;
    const double turns = 27.3 * t + line * 0.25 + 0.053 * std::sin(tau * 3.71 * t);
    const double elev = 0.5 + 0.5 * std::sin(tau * 27.3 * (13.0 + 0.61803398875) * t + phase);
    const auto col = std::lround((turns - std::floor(turns)) * (w - 1)) % (w - 1);
    const auto row = std::lround(elev * (h - 1));
    const size_t index = row * w + col;
    if (used[index]) continue;
    used[index] = true;
    float xyz[3];
    std::memcpy(xyz, cloud.data.data() + row * cloud.row_step + col * cloud.point_step, 12);
    const float d2 = xyz[0] * xyz[0] + xyz[1] * xyz[1] + xyz[2] * xyz[2];
    if (!std::isfinite(d2) || d2 < 0.01f || d2 > max_range * max_range) continue;
    // Range sigma interpolates the two specified bounds. Noise is applied
    // once, in the sensor frame, before the mounting transform.
    const double range = std::sqrt(d2);
    const double near_weight = std::max(0.0, std::min(1.0, (10.0 - range) / 9.8));
    const double sigma = range_sigma_far_ + (range_sigma_near_ - range_sigma_far_) * near_weight;
    const double measured = range + sigma * normal_(rng_);
    if (measured < 0.1 || measured > max_range) continue;
    const double yaw = std::atan2(xyz[1], xyz[0]) + angle_sigma_ * normal_(rng_);
    const double pitch =
      std::atan2(xyz[2], std::hypot(xyz[0], xyz[1])) + angle_sigma_ * normal_(rng_);
    const double planar = measured * std::cos(pitch);
    out.points.emplace_back();
    auto & p = out.points.back();
    p.x = planar * std::cos(yaw);
    p.y = planar * std::sin(yaw);
    p.z = measured * std::sin(pitch);
    p.reflectivity = reflectivity_;
    p.line = line;
    p.tag = 0x10;
    // All ranges in this slice share one instantaneous Gazebo pose.
    p.offset_time = static_cast<uint32_t>(ns - out.timebase);
  }
  // Emit a full budget immediately. Partial windows flush at the next boundary.
  if (packet_rays_ == rate_ / hz_) publish_packet();
}
}  // namespace ign_sim_pointcloud_tool
