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

inline double RawToPwmUs(int value, int raw_minimum, int raw_center, int raw_maximum,
  int pwm_minimum, int pwm_center, int pwm_maximum)
{
  if (raw_minimum >= raw_center || raw_center >= raw_maximum) {
    return 0.0;
  }
  if (value <= raw_center) {
    const double ratio = std::clamp(
      static_cast<double>(value - raw_minimum) / static_cast<double>(raw_center - raw_minimum),
      0.0, 1.0);
    return static_cast<double>(pwm_minimum) + ratio * (pwm_center - pwm_minimum);
  }
  const double ratio = std::clamp(
    static_cast<double>(value - raw_center) / static_cast<double>(raw_maximum - raw_center),
    0.0, 1.0);
  return static_cast<double>(pwm_center) + ratio * (pwm_maximum - pwm_center);
}

}  // namespace go2_elrs
