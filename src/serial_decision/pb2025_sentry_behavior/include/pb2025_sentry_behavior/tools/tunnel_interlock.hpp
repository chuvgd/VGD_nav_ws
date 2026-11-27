#ifndef PB2025_SENTRY_BEHAVIOR__TOOLS__TUNNEL_INTERLOCK_HPP_
#define PB2025_SENTRY_BEHAVIOR__TOOLS__TUNNEL_INTERLOCK_HPP_

#include <algorithm>
#include <chrono>
#include <cstdint>

// 过洞状态机设计
namespace pb2025_sentry_behavior
{
class TunnelInterlock
{
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;
  enum class Zone {Clear, Approach, Guard};

  struct Command
  {
    uint32_t request_id = 0;
    bool fold_gimbal = false;
    float velocity_scale = 1.0f;
  };

  explicit TunnelInterlock(uint32_t initial_id) : request_id_(initial_id == 0 ? 1 : initial_id) {}

  void receiveRegion(Zone zone, TimePoint now)
  {
    // 判定是否是最新的区域
    const bool stale = has_region_ && now - region_at_ > timeout_;
    region_at_ = now;
    has_region_ = true;
    if (zone == Zone::Clear) {
      // 对于当前没有命令或者是折叠的状态（此是是已经出洞）
      // 重置
      if (!have_command_ || folded_) {
        advanceRequest();
      }
      // 对于非洞的区域，更新哨兵状态
      have_command_ = true;
      folded_ = false;
      phase_ = Phase::Outside;
      settling_ = false;
      return;
    }
    // 状态切换——根据区域状态而定
    if (phase_ == Phase::Outside) {
      // 在洞外且触发靠近洞区域则触发减速停车
      phase_ = zone == Zone::Approach ? Phase::Braking : Phase::Settling;
      phase_at_ = now;
    }
    // 处于刹车状态并且触发特定区域状态或者状态超时，直接触发退化保护
    if (phase_ == Phase::Braking && (zone == Zone::Guard || stale)) {
      // 直接停车
      phase_ = Phase::Settling;
    }
  }

  // 下位机完成标志位，和发送的折叠id需要匹配且只有完成折叠才确认已经折叠
  void receiveFeedback(uint32_t request_id, uint8_t folded)
  {
    if (folded_ && request_id == request_id_ && folded <= 1) {
      acknowledged_ = folded == 1;
    }
  }

  void observeMotion(bool stopped)
  {
    if (!stopped) {
      settling_ = false;
    }
  }

  Command tick(
    TimePoint now, std::chrono::milliseconds ramp, TimePoint odom_at, bool stopped,
    std::chrono::milliseconds stop_dwell)
  {
    // 保证里程计信息是较新的
    const bool odom_fresh = odom_at != TimePoint::min() && now - odom_at <= odom_timeout_;
    // 如果没有区域或者已经不是最新的区域
    if (!has_region_ || now - region_at_ > timeout_) {
      settling_ = false;
      if (phase_ == Phase::Braking) {
        phase_ = Phase::Settling;
      }
      if (folded_) {
        phase_ = Phase::Waiting;
      }
      return {0u, folded_, 0.0f};
    }

    if (phase_ == Phase::Outside) {
      return {request_id_, false, 1.0f};
    }

    // 过洞过程按照时间进行比例
    const auto progress = static_cast<float>(std::max(0.0, std::min(
      1.0, std::chrono::duration<double>(now - phase_at_) / ramp)));

    if (phase_ == Phase::Braking) {
      if (progress == 1.0f || !odom_fresh) {
        phase_ = Phase::Settling;
      }
      // 减速返回的速度比例，按照过程进行减速速度缩放
      return {request_id_, false, odom_fresh ? 1.0f - progress : 0.0f};
    }

    if (phase_ == Phase::Settling) {
      if (!odom_fresh || !stopped) {
        settling_ = false;
      } else if (!settling_) {
        phase_at_ = now;
        settling_ = true;
      } else if (odom_at - phase_at_ >= stop_dwell) {
        advanceRequest();
        have_command_ = true;
        folded_ = true;
        phase_ = Phase::Waiting;
      }
      return {have_command_ ? request_id_ : 0u, folded_, 0.0f};
    }

    if (phase_ == Phase::Passing && (!acknowledged_ || !odom_fresh)) {
      phase_ = Phase::Waiting;
    }
    if (phase_ == Phase::Waiting) {
      if (acknowledged_ && odom_fresh && stopped) {
        phase_ = Phase::Passing;
        phase_at_ = now;
      }
      return {request_id_, true, 0.0f};
    }
    return {request_id_, true, progress};
  }

private:
  enum class Phase {Outside, Braking, Settling, Waiting, Passing};

  // 重置确认状态，开始新请求前将过去确认状态清理，防止上一次的确认状态影响下一轮折叠的确认
  // 这里的if会进行成员变量的更新，前置自加，将请求折叠id进行更新
  void advanceRequest()
  {
    if (++request_id_ == 0) {
      ++request_id_;
    }
    acknowledged_ = false;
  }

  const std::chrono::milliseconds timeout_{300};
  const std::chrono::milliseconds odom_timeout_{150};
  uint32_t request_id_;
  TimePoint region_at_{};
  TimePoint phase_at_{};
  Phase phase_ = Phase::Outside;
  bool has_region_ = false;
  bool have_command_ = false;
  bool settling_ = false;
  bool folded_ = false;
  bool acknowledged_ = false;
};
}  // namespace pb2025_sentry_behavior

#endif  // PB2025_SENTRY_BEHAVIOR__TOOLS__TUNNEL_INTERLOCK_HPP_
