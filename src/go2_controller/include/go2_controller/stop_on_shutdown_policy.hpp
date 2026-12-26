#pragma once

#include <cmath>

namespace go2_controller
{

/// Tracks whether the latest velocity command requests motion and hands out a
/// single StopMove request per outstanding motion command. Pure logic without
/// ROS dependencies so the shutdown decision is testable in isolation.
class StopOnShutdownPolicy
{
public:
  static constexpr double kDefaultTolerance = 1e-6;

  explicit StopOnShutdownPolicy(double tolerance = kDefaultTolerance)
  : tolerance_(tolerance)
  {
  }

  /// Record the latest /cmd_vel_out velocity components.
  void NoteVelocity(double vx, double vy, double vyaw)
  {
    motion_commanded_ = std::abs(vx) > tolerance_ || std::abs(vy) > tolerance_ ||
      std::abs(vyaw) > tolerance_;
    if (motion_commanded_) {
      stop_consumed_ = false;
    }
  }

  /// True while the latest velocity command requests motion.
  bool motion_commanded() const
  {
    return motion_commanded_;
  }

  /// Return true exactly once per outstanding motion command.
  bool ConsumeStopRequest()
  {
    if (!motion_commanded_ || stop_consumed_) {
      return false;
    }
    stop_consumed_ = true;
    return true;
  }

private:
  double tolerance_;
  bool motion_commanded_{false};
  bool stop_consumed_{false};
};

}  // namespace go2_controller
