#ifndef PB2025_SENTRY_BEHAVIOR__TOOLS__TUNNEL_APPROACH_HPP_
#define PB2025_SENTRY_BEHAVIOR__TOOLS__TUNNEL_APPROACH_HPP_

#include <chrono>
#include <optional>

// 防抖滤波器，必须在超时时间内都是保证是!approach && clear才能保证展开云台
namespace pb2025_sentry_behavior
{
class TunnelApproach
{
public:
  using Clock = std::chrono::steady_clock;

  bool update(bool approach, bool clear, Clock::time_point now, std::chrono::milliseconds dwell)
  {
    if (approach || !clear) {
      clear_since_.reset();
      active_ = active_ || approach;
    } else if (active_) {
      if (!clear_since_) clear_since_ = now;
      if (now - *clear_since_ >= dwell) active_ = false;
    }
    return active_;
  }

  void interruptClearance() { clear_since_.reset(); }

private:
  bool active_ = false;
  std::optional<Clock::time_point> clear_since_;
};
}  // namespace pb2025_sentry_behavior

#endif  // PB2025_SENTRY_BEHAVIOR__TOOLS__TUNNEL_APPROACH_HPP_
