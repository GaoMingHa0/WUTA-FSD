#pragma once

#include "controller/MPC.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <optional>
#include <string>

namespace controller {
class MpcFallback {
public:
  using Clock = std::chrono::steady_clock;
  using Time = Clock::time_point;
  enum class Phase { Normal, Hold, Braking };
  struct Limits {
    double hold_sec{0.06}, timeout_sec{0.20}, decel{2.0}, opening_rate{3.0};
    double max_age_sec{0.24}, position{0.5}, yaw{0.15}, velocity{2.0};
  } limits;

  Phase phase() const { return phase_; }
  bool expired(Time now) const {
    return phase_ != Phase::Normal && seconds(now - first_failure_) >= limits.timeout_sec;
  }
  void reset() {
    const auto config = limits;
    *this = MpcFallback{};
    limits = config;
  }
  void invalidateHistory() {
    steering_.clear();
    successes_ = 0;
  }

  // 超时由节点在求解前后及输入回调中优先检查，不允许迟到的成功解清除故障。
  void observe(bool valid, Time now, double speed) {
    failures_[cursor_] = !valid;
    cursor_ = (cursor_ + 1) % failures_.size();
    const bool frequent = std::count(failures_.begin(), failures_.end(), true) >= 5;
    if (phase_ == Phase::Normal) {
      if (valid) return;
      first_failure_ = now;
      phase_ = Phase::Hold;
      opening_ = std::min(0.0, opening_);
      recovering_ = false;
    }
    successes_ = valid ? successes_ + 1 : 0;
    if (successes_ >= 3 && !frequent) {
      phase_ = Phase::Normal;
      successes_ = 0;
      recovering_ = true;
    } else if (phase_ == Phase::Hold &&
               (frequent || seconds(now - first_failure_) >= limits.hold_sec)) {
      phase_ = Phase::Braking;
      brake_start_ = now;
      initial_speed_ = speed;
    }
  }

  double targetSpeed(Time now, double dt) const {
    return std::max(0.0, initial_speed_ - limits.decel * (seconds(now - brake_start_) + dt));
  }
  double opening(double request, double dt) {
    if (phase_ == Phase::Hold) return opening_;
    if (phase_ == Phase::Braking) request = std::min(0.0, request);
    if (recovering_ || phase_ == Phase::Braking) {
      const double step = limits.opening_rate * dt;
      opening_ = std::clamp(request, opening_ - step, opening_ + step);
      if (opening_ == request) recovering_ = false;
    } else {
      opening_ = request;
    }
    return opening_;
  }

  void remember(Time start, const MpcState &measured, const MpcReference &ref,
                const MpcResult &result) {
    solved_ = start;
    steering_ = result.steering;
    prediction_ = result.prediction;
    origin_ = measured;
    reference_ = ref.states;
  }

  std::optional<double> historicalSteer(Time now, const MpcState &measured,
      const MpcReference &ref, const MpcConfig &cfg, double previous, double dt,
      std::string &rejection) const {
    rejection.clear();
    const double age = seconds(now - solved_);
    const auto reject = [&](const std::string &reason) {
      rejection = reason;
      if (!steering_.empty()) rejection += " age_ms=" + std::to_string(age * 1000);
      return std::nullopt;
    };
    if (steering_.empty()) return reject("no_history");
    if (age < 0 || age > limits.max_age_sec) return reject("history_age");
    if (age >= cfg.dt * steering_.size()) return reject("prediction_exhausted");
    if (ref.inputs.size() < static_cast<size_t>(cfg.min_horizon) ||
        ref.states.size() != ref.inputs.size() + 1) return reject("invalid_reference: " + ref.status);
    const double index = age / cfg.dt;
    const size_t k = static_cast<size_t>(index);
    const double fraction = index - k;
    // 预测状态从 t+dt 开始，参考状态从 t 开始。航向跨 ±π 时沿短弧插值。
    const auto matches = [&](const char *source, const MpcState &a, const MpcState &b,
                             const MpcState &actual) {
      const MpcState expected = a + fraction * (b - a);
      const double yaw = a[2] + fraction * std::remainder(b[2] - a[2], 2 * M_PI);
      const auto within = [&](const char *name, double error, double limit) {
        if (error <= limit) return true;
        reject(std::string(source) + name + "=" + std::to_string(error) +
               " limit=" + std::to_string(limit));
        return false;
      };
      return within(".position_m", (expected.head<2>() - actual.head<2>()).norm(), limits.position) &&
             within(".yaw_rad", std::abs(std::remainder(yaw - actual[2], 2 * M_PI)), limits.yaw) &&
             within(".velocity_mps", (expected.tail<2>() - actual.tail<2>()).norm(), limits.velocity);
    };
    if (k >= steering_.size() || !std::isfinite(steering_[k])) return reject("invalid_steering");
    if (!matches("prediction", k ? prediction_[k - 1] : origin_, prediction_[k], measured) ||
        !matches("reference_now", reference_[k], reference_[k + 1], ref.states.front()))
      return std::nullopt;
    if (k + 2 >= reference_.size()) return reject("reference_exhausted");
    if (!matches("reference_next", reference_[k + 1], reference_[k + 2], ref.states[1]))
      return std::nullopt;
    // 转角是区间控制量，按预测区间零阶保持，再按控制周期限速。
    const double step = cfg.max_steer_rate * dt;
    return std::clamp(std::clamp(steering_[k], previous - step, previous + step),
                      -cfg.max_steer, cfg.max_steer);
  }

private:
  static double seconds(Clock::duration d) { return std::chrono::duration<double>(d).count(); }
  Phase phase_{Phase::Normal};
  Time first_failure_{}, brake_start_{}, solved_{};
  std::array<bool, 10> failures_{};
  size_t cursor_{0}, successes_{0};
  bool recovering_{false};
  double opening_{0}, initial_speed_{0};
  MpcState origin_{MpcState::Zero()};
  std::vector<MpcState> prediction_, reference_;
  std::vector<double> steering_;
};
} // namespace controller
