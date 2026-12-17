#pragma once

#include "go2_elrs/crsf_decoder.hpp"

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>

#include <array>
#include <chrono>
#include <cstdint>
#include <string>

namespace go2_elrs
{

class CrsfReceiverNode : public rclcpp::Node
{
public:
  CrsfReceiverNode();
  ~CrsfReceiverNode() override;

private:
  void DeclareParameters();
  void ReadSerial();
  bool OpenSerial();
  void CloseSerial();
  void TimerCallback();
  void PublishStop();
  double AxisValue(std::size_t channel, bool inverted) const;
  double SpeedCap(std::size_t channel, int pot_min, int pot_max, double minimum, double maximum) const;

  std::string device_;
  std::string output_topic_;
  int baud_rate_{420000};
  int roll_channel_{1};
  int pitch_channel_{2};
  int yaw_channel_{3};
  int translation_speed_channel_{6};
  int yaw_speed_channel_{4};
  int enable_channel_{5};
  int channel_min_{172};
  int channel_center_{992};
  int channel_max_{1811};
  int enable_high_threshold_{1500};
  int pot_min_{172};
  int pot_max_{1811};
  int yaw_pot_min_{172};
  int yaw_pot_max_{1811};
  int pwm_min_us_{988};
  int pwm_center_us_{1500};
  int pwm_max_us_{2012};
  double deadband_{0.05};
  double minimum_translation_speed_{0.0};
  double maximum_translation_speed_{0.8};
  double minimum_yaw_speed_{0.0};
  double maximum_yaw_speed_{1.0};
  double frame_timeout_sec_{0.25};
  double publish_rate_hz_{50.0};
  bool invert_roll_{false};
  bool invert_pitch_{false};
  bool invert_yaw_{false};

  int serial_fd_{-1};
  CrsfDecoder decoder_;
  std::array<std::uint16_t, 16> channels_{};
  std::chrono::steady_clock::time_point last_frame_time_{};
  bool have_frame_{false};
  bool stop_sent_{true};
  bool enabled_logged_{false};
  bool debug_all_channels_{false};

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace go2_elrs
