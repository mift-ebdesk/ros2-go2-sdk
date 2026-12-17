#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>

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

class DebouncedMomentaryButton
{
public:
  bool Update(int value, int pressed_threshold, int released_threshold, std::size_t debounce_frames)
  {
    const bool candidate_pressed = pressed_ ? value < released_threshold : value <= pressed_threshold;
    if (candidate_pressed == pressed_) {
      candidate_frames_ = 0;
      return false;
    }

    if (candidate_frames_ == 0 || candidate_pressed != candidate_pressed_) {
      candidate_pressed_ = candidate_pressed;
      candidate_frames_ = 1;
    } else {
      ++candidate_frames_;
    }

    if (candidate_frames_ < std::max<std::size_t>(debounce_frames, 1)) {
      return false;
    }

    pressed_ = candidate_pressed_;
    candidate_frames_ = 0;
    return pressed_;
  }

  bool IsPressed() const
  {
    return pressed_;
  }

  void Reset()
  {
    pressed_ = false;
    candidate_pressed_ = false;
    candidate_frames_ = 0;
  }

private:
  bool pressed_{false};
  bool candidate_pressed_{false};
  std::size_t candidate_frames_{0};
};

enum class PostureAction
{
  None,
  StandUp,
  StandDown,
  ConflictingPresses,
};

class PostureActionGate
{
public:
  PostureAction Update(
    int stand_up_value, int stand_down_value, bool enabled,
    int pressed_threshold, int released_threshold, std::size_t debounce_frames)
  {
    if (!enabled) {
      Reset();
      return PostureAction::None;
    }

    const bool stand_up_pressed = stand_up_button_.Update(
      stand_up_value, pressed_threshold, released_threshold, debounce_frames);
    const bool stand_down_pressed = stand_down_button_.Update(
      stand_down_value, pressed_threshold, released_threshold, debounce_frames);

    if (!armed_) {
      const bool both_released = stand_up_value >= released_threshold &&
        stand_down_value >= released_threshold && !stand_up_button_.IsPressed() &&
        !stand_down_button_.IsPressed();
      release_frames_ = both_released ? release_frames_ + 1 : 0;
      if (release_frames_ >= std::max<std::size_t>(debounce_frames, 1)) {
        armed_ = true;
        release_frames_ = 0;
      }
      return PostureAction::None;
    }

    if (stand_up_pressed && stand_down_pressed) {
      Reset();
      return PostureAction::ConflictingPresses;
    }
    if (stand_up_pressed) {
      armed_ = false;
      return PostureAction::StandUp;
    }
    if (stand_down_pressed) {
      armed_ = false;
      return PostureAction::StandDown;
    }
    return PostureAction::None;
  }

  bool IsArmed() const
  {
    return armed_;
  }

  void Reset()
  {
    armed_ = false;
    release_frames_ = 0;
    stand_up_button_.Reset();
    stand_down_button_.Reset();
  }

private:
  bool armed_{false};
  std::size_t release_frames_{0};
  DebouncedMomentaryButton stand_up_button_;
  DebouncedMomentaryButton stand_down_button_;
};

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

inline bool IsHeadlightChannelConfigurationValid(
  int headlight_channel, int enable_channel, int roll_channel, int pitch_channel, int yaw_channel,
  int translation_speed_channel, int yaw_speed_channel, int stand_up_channel, int stand_down_channel)
{
  if (headlight_channel < 1 || headlight_channel > 16) {
    return false;
  }
  return headlight_channel != enable_channel && headlight_channel != roll_channel &&
    headlight_channel != pitch_channel && headlight_channel != yaw_channel &&
    headlight_channel != translation_speed_channel && headlight_channel != yaw_speed_channel &&
    headlight_channel != stand_up_channel && headlight_channel != stand_down_channel;
}

inline bool IsHeadlightOn(int value, int raw_minimum, int raw_center, int raw_maximum,
  int pwm_minimum, int pwm_center, int pwm_maximum, int on_threshold_us)
{
  return RawToPwmUs(value, raw_minimum, raw_center, raw_maximum,
    pwm_minimum, pwm_center, pwm_maximum) >= on_threshold_us;
}

class DebouncedPosition
{
public:
  bool Update(bool position, std::size_t debounce_frames)
  {
    if (!initialized_) {
      initialized_ = true;
      position_ = position;
      candidate_ = position;
      candidate_frames_ = 0;
      return false;
    }
    if (position == position_) {
      candidate_ = position;
      candidate_frames_ = 0;
      return false;
    }
    if (candidate_frames_ == 0 || candidate_ != position) {
      candidate_ = position;
      candidate_frames_ = 1;
    } else {
      ++candidate_frames_;
    }
    if (candidate_frames_ < std::max<std::size_t>(debounce_frames, 1)) {
      return false;
    }
    position_ = candidate_;
    candidate_frames_ = 0;
    return true;
  }

  bool Position() const {return position_;}

  void Seed(bool position)
  {
    initialized_ = true;
    position_ = position;
    candidate_ = position;
    candidate_frames_ = 0;
  }

  void Reset() { *this = DebouncedPosition{}; }

private:
  bool initialized_{false};
  bool position_{false};
  bool candidate_{false};
  std::size_t candidate_frames_{0};
};

}  // namespace go2_elrs
