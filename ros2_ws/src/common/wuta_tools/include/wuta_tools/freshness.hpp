#pragma once

#include <chrono>
#include <rclcpp/time.hpp>

namespace wuta_tools
{
class Freshness
{
  using Clock = std::chrono::steady_clock;

public:
  bool accept(const rclcpp::Time & stamp, const rclcpp::Time & now, double timeout = 0.5)
  {
    if (stamp.nanoseconds() <= 0 || stamp.nanoseconds() <= stamp_ns_ ||
        !validAge(stamp.nanoseconds(), now, timeout)) return false;
    stamp_ns_ = stamp.nanoseconds();
    touch();
    return true;
  }

  void touch() { received_ = Clock::now(); }
  bool seen() const { return received_ != Clock::time_point{}; }
  bool alive(double timeout = 0.5) const
  {
    return seen() && Clock::now() - received_ <= std::chrono::duration<double>(timeout);
  }
  bool fresh(const rclcpp::Time & now, double timeout = 0.5) const
  {
    return stamp_ns_ > 0 && alive(timeout) && validAge(stamp_ns_, now, timeout);
  }
  void reset() { *this = Freshness{}; }

private:
  static bool validAge(int64_t stamp, const rclcpp::Time & now, double timeout)
  {
    const double age = (now.nanoseconds() - stamp) * 1e-9;
    return age >= -0.05 && age <= timeout;
  }
  int64_t stamp_ns_{0};
  Clock::time_point received_{};
};
}  // namespace wuta_tools
