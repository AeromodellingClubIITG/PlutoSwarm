#pragma once

#include <cmath>
#include <cstdint>
#include <cstdlib>

class AltitudeWaypoints {
public:
  enum class State : uint8_t {
    Idle, Pending, Running, Complete, Cancelled, Rejected, Expired, Unreached
  };

  struct Point {
    int16_t offsetMm;
    uint16_t durationMs;
  };

  static constexpr uint8_t MaxPoints = 8;
  static constexpr int16_t MaxOffsetMm = 300;
  static constexpr uint32_t LeaseMs = 300;
  static constexpr uint32_t MaxUpdateGapMs = 150;
  static constexpr uint32_t SettleTimeoutMs = 2000;

  // A lease without points can only renew a plan already staged by this run.
  bool lease(uint32_t token, uint32_t now, const Point *points, uint8_t count)
  {
    expire(now);
    if (token == 0 || (active() && token != token_)) {
      return false;
    }
    if (token == token_) {
      if (active()) {
        lastLease_ = now;
      }
      return active() || state_ == State::Complete;
    }
    if (count == 0 || count > MaxPoints || points == nullptr) {
      return false;
    }

    int32_t previous = 0;
    for (uint8_t i = 0; i < count; ++i) {
      const Point &point = points[i];
      if (std::abs(point.offsetMm) > MaxOffsetMm || point.durationMs < 500
          || point.durationMs > 10000
          || std::abs(point.offsetMm - previous) * 1571 > 150 * point.durationMs) {
        return false;
      }
      previous = point.offsetMm;
    }
    for (uint8_t i = 0; i < count; ++i) {
      points_[i] = points[i];
    }
    token_ = token;
    count_ = count;
    reached_ = 0;
    lastLease_ = now;
    offsetMm_ = 0;
    state_ = State::Pending;
    return true;
  }

  void cancel()
  {
    if (active()) {
      state_ = State::Cancelled;
    }
  }

  bool update(uint32_t now, bool flightReady, bool canStart, float measuredCm, float measuredRate,
              float ceilingCm, float &targetCm, float &rateCms)
  {
    expire(now);
    if (!active()) {
      return false;
    }
    if (!flightReady) {
      state_ = state_ == State::Pending ? State::Rejected : State::Cancelled;
      return false;
    }
    if (state_ == State::Pending) {
      if (!canStart || !hasClearance(measuredCm, ceilingCm)) {
        state_ = State::Rejected;
        return false;
      }
      anchorCm_ = measuredCm;
      started_ = now;
      state_ = State::Running;
    } else if (!hasClearance(anchorCm_, ceilingCm)) {
      state_ = State::Cancelled;
      return false;
    }
    lastUpdate_ = now;

    const Point &point = points_[reached_];
    const uint32_t elapsed = now - started_;
    if (elapsed >= point.durationMs) {
      offsetMm_ = point.offsetMm;
      targetCm = anchorCm_ + offsetMm_ * 0.1f;
      rateCms = 0.0f;
      if (std::fabs(measuredCm - targetCm) <= 4.0f && std::fabs(measuredRate) <= 8.0f) {
        ++reached_;
        started_ = now;
        if (reached_ == count_) {
          state_ = State::Complete;
        }
      } else if (elapsed - point.durationMs >= SettleTimeoutMs) {
        state_ = State::Unreached;
        return false;
      }
      return true;
    }

    constexpr float pi = 3.14159265358979323846f;
    const float phase = pi * static_cast<float>(elapsed) / point.durationMs;
    const int16_t previous = reached_ > 0 ? points_[reached_ - 1].offsetMm : 0;
    const float delta = point.offsetMm - previous;
    const float offset = previous + delta * (1.0f - std::cos(phase)) * 0.5f;
    targetCm = anchorCm_ + offset * 0.1f;
    rateCms = 50.0f * pi * delta / point.durationMs * std::sin(phase);
    offsetMm_ = static_cast<int16_t>(std::lround(offset));
    return true;
  }

  State state() const { return state_; }
  uint32_t token() const { return token_; }
  int16_t offsetMm() const { return offsetMm_; }
  uint8_t reached() const { return reached_; }

private:
  bool active() const { return state_ == State::Pending || state_ == State::Running; }

  bool hasClearance(float anchorCm, float ceilingCm) const
  {
    for (uint8_t i = 0; i < count_; ++i) {
      const float height = anchorCm + points_[i].offsetMm * 0.1f;
      if (height < 20.0f || height >= ceilingCm) {
        return false;
      }
    }
    return true;
  }

  void expire(uint32_t now)
  {
    if ((active() && now - lastLease_ >= LeaseMs)
        || (state_ == State::Running && now - lastUpdate_ >= MaxUpdateGapMs)) {
      state_ = State::Expired;
    }
  }

  Point points_[MaxPoints]{};
  State state_ = State::Idle;
  uint32_t token_ = 0;
  uint32_t lastLease_ = 0;
  uint32_t lastUpdate_ = 0;
  uint32_t started_ = 0;
  float anchorCm_ = 0.0f;
  int16_t offsetMm_ = 0;
  uint8_t count_ = 0;
  uint8_t reached_ = 0;
};
