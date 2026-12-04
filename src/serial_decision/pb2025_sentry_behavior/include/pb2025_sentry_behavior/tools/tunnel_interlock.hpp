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
  enum class Zone { Clear, Approach, Guard };

  struct Command
  {
    uint32_t request_id = 0;
    bool fold_gimbal = false;
    float velocity_scale = 1.0f;
  };

  explicit TunnelInterlock(uint32_t initial_id = 0) : request_id_(initial_id) {}

  void receiveRegion(Zone zone, TimePoint now)
  {
    // 判定是否是最新的区域
    const bool stale = has_region_ && now - region_at_ > timeout_;
    region_at_ = now;
    has_region_ = true;
    if (zone == Zone::Clear) {
      // 对于非洞的区域，更新哨兵状态
      folded_ = false;
      phase_ = Phase::Outside;
      commanded_stop_since_ = TimePoint::min();
      return;
    }
    // 状态切换——根据区域状态而定
    if (phase_ == Phase::Outside) {
      // 在洞外且触发靠近洞区域则触发减速停车
      phase_ = zone == Zone::Approach ? Phase::Braking : Phase::Settling;
      phase_at_ = now;
      commanded_stop_since_ = TimePoint::min();
    }
    // 处于刹车状态并且触发特定区域状态或者状态超时，直接触发退化保护
    if (phase_ == Phase::Braking && (zone == Zone::Guard || stale)) {
      // 直接停车
      phase_ = Phase::Settling;
      phase_at_ = now;
      commanded_stop_since_ = TimePoint::min();
    }
  }

  // 下位机完成标志位，和发送的折叠id需要匹配且只有完成折叠才确认已经折叠
  void receiveFeedback(uint32_t request_id, uint8_t folded)
  {
    if (folded_ && request_id == request_id_ && folded <= 1) {
      acknowledged_ = folded == 1;
    }
  }

  void observeCommandedVelocity(bool stopped, TimePoint now)
  {
    // Only a continuously valid zone and a zero published command may start the dwell.
    if (!stopped) {
      commanded_stop_since_ = TimePoint::min();
    } else if (commanded_stop_since_ == TimePoint::min()) {
      commanded_stop_since_ = now;
    }
  }

  Command tick(TimePoint now, std::chrono::milliseconds ramp, std::chrono::milliseconds stop_dwell)
  {
    // 如果没有区域或者已经不是最新的区域
    if (!has_region_ || now - region_at_ > timeout_) {
      if (phase_ == Phase::Braking) {
        phase_ = Phase::Settling;
        phase_at_ = now;
        commanded_stop_since_ = TimePoint::min();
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
    const auto progress = static_cast<float>(
      std::max(0.0, std::min(1.0, std::chrono::duration<double>(now - phase_at_) / ramp)));

    if (phase_ == Phase::Braking) {
      if (progress == 1.0f) {
        phase_ = Phase::Settling;
        phase_at_ = now;
        commanded_stop_since_ = TimePoint::min();
      }
      // 减速返回的速度比例，按照过程进行减速速度缩放
      return {request_id_, false, 1.0f - progress};
    }

    if (phase_ == Phase::Settling) {
      if (
        commanded_stop_since_ != TimePoint::min() && commanded_stop_since_ >= phase_at_ &&
        now - commanded_stop_since_ >= stop_dwell) {
        if (has_request_) {
          advanceRequest();
        }
        has_request_ = true;
        folded_ = true;
        phase_ = Phase::Waiting;
      }
      return {request_id_, folded_, 0.0f};
    }

    if (phase_ == Phase::Passing && !acknowledged_) {
      phase_ = Phase::Waiting;
    }
    if (phase_ == Phase::Waiting) {
      if (acknowledged_ && commanded_stop_since_ != TimePoint::min()) {
        phase_ = Phase::Passing;
        phase_at_ = now;
        commanded_stop_since_ = TimePoint::min();
      }
      return {request_id_, true, 0.0f};
    }
    return {request_id_, true, progress};
  }

private:
  enum class Phase { Outside, Braking, Settling, Waiting, Passing };

  // 重置确认状态，开始新请求前将过去确认状态清理，防止上一次的确认状态影响下一轮折叠的确认
  // 这里的if会进行成员变量的更新，前置自加，将请求折叠id进行更新
  void advanceRequest()
  {
    ++request_id_;
    acknowledged_ = false;
  }

  const std::chrono::milliseconds timeout_{300};
  uint32_t request_id_;
  TimePoint region_at_{};
  TimePoint phase_at_{};
  TimePoint commanded_stop_since_ = TimePoint::min();
  Phase phase_ = Phase::Outside;
  bool has_region_ = false;
  bool has_request_ = false;
  bool folded_ = false;
  bool acknowledged_ = false;
};
}  // namespace pb2025_sentry_behavior

#endif  // PB2025_SENTRY_BEHAVIOR__TOOLS__TUNNEL_INTERLOCK_HPP_
