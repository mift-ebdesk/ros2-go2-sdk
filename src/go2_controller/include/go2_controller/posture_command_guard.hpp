#pragma once

#include <chrono>

namespace go2_controller
{

class PostureCommandGuard
{
public:
  using Clock = std::chrono::steady_clock;

  explicit PostureCommandGuard(Clock::duration lockout = std::chrono::seconds(5))
  : lockout_(lockout)
  {
  }

  bool TryAcquire(Clock::time_point now = Clock::now())
  {
    if (has_last_command_ && now - last_command_time_ < lockout_) {
      return false;
    }
    last_command_time_ = now;
    has_last_command_ = true;
    return true;
  }

private:
  Clock::duration lockout_;
  Clock::time_point last_command_time_{};
  bool has_last_command_{false};
};

}  // namespace go2_controller
