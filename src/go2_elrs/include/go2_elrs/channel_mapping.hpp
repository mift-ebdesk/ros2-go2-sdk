#pragma once

#include <algorithm>
#include <cmath>

namespace go2_elrs
{

inline double NormalizeAxis(int value, int minimum, int center, int maximum, double deadband, bool inverted)
{
  if (minimum >= center || center >= maximum) {
    return 0.0;
  }

  double normalized = value >= center
      ? static_cast<double>(value - center) / static_cast<double>(maximum - center)
      : static_cast<double>(value - center) / static_cast<double>(center - minimum);
  normalized = std::clamp(normalized, -1.0, 1.0);
  const double bounded_deadband = std::clamp(deadband, 0.0, 0.99);
  const double magnitude = std::abs(normalized);
  if (magnitude <= bounded_deadband) {
    return 0.0;
  }
  normalized = std::copysign((magnitude - bounded_deadband) / (1.0 - bounded_deadband), normalized);
  return inverted ? -normalized : normalized;
}

inline double MapSpeedCap(int value, int minimum, int maximum, double minimum_speed, double maximum_speed)
{
  if (minimum >= maximum || minimum_speed < 0.0 || maximum_speed < minimum_speed) {
    return 0.0;
  }
  const double ratio = std::clamp(
    static_cast<double>(value - minimum) / static_cast<double>(maximum - minimum), 0.0, 1.0);
  return minimum_speed + ratio * (maximum_speed - minimum_speed);
}

inline bool IsRemoteEnabled(int switch_value, int high_threshold)
{
  return switch_value >= high_threshold;
}

}  // namespace go2_elrs
