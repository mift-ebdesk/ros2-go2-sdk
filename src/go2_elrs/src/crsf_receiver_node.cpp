#include "go2_elrs/crsf_receiver_node.hpp"

#include "go2_elrs/channel_mapping.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <asm/ioctls.h>
#include <asm/termbits.h>
#include <sys/ioctl.h>
#include <stdexcept>
#include <unistd.h>

namespace go2_elrs
{
namespace
{
constexpr std::size_t kReadBufferSize = 256;

}

CrsfReceiverNode::CrsfReceiverNode()
: Node("crsf_receiver_node")
{
  DeclareParameters();
  device_ = get_parameter("device").as_string();
  output_topic_ = get_parameter("output_topic").as_string();
  baud_rate_ = get_parameter("baud_rate").as_int();
  roll_channel_ = get_parameter("roll_channel").as_int();
  pitch_channel_ = get_parameter("pitch_channel").as_int();
  yaw_channel_ = get_parameter("yaw_channel").as_int();
  translation_speed_channel_ = get_parameter("translation_speed_channel").as_int();
  yaw_speed_channel_ = get_parameter("yaw_speed_channel").as_int();
  enable_channel_ = get_parameter("enable_channel").as_int();
  stand_up_channel_ = get_parameter("stand_up_channel").as_int();
  stand_down_channel_ = get_parameter("stand_down_channel").as_int();
  headlight_channel_ = get_parameter("headlight_channel").as_int();
  headlight_on_threshold_us_ = get_parameter("headlight_on_threshold_us").as_int();
  channel_min_ = get_parameter("channel_min").as_int();
  channel_center_ = get_parameter("channel_center").as_int();
  channel_max_ = get_parameter("channel_max").as_int();
  enable_high_threshold_ = get_parameter("enable_high_threshold").as_int();
  action_pressed_threshold_ = get_parameter("action_pressed_threshold").as_int();
  action_released_threshold_ = get_parameter("action_released_threshold").as_int();
  action_debounce_frames_ = get_parameter("action_debounce_frames").as_int();
  headlight_debounce_frames_ = get_parameter("headlight_debounce_frames").as_int();
  pot_min_ = get_parameter("pot_min").as_int();
  pot_max_ = get_parameter("pot_max").as_int();
  yaw_pot_min_ = get_parameter("yaw_pot_min").as_int();
  yaw_pot_max_ = get_parameter("yaw_pot_max").as_int();
  pwm_min_us_ = get_parameter("pwm_min_us").as_int();
  pwm_center_us_ = get_parameter("pwm_center_us").as_int();
  pwm_max_us_ = get_parameter("pwm_max_us").as_int();
  deadband_ = get_parameter("deadband").as_double();
  minimum_translation_speed_ = get_parameter("minimum_translation_speed").as_double();
  maximum_translation_speed_ = get_parameter("maximum_translation_speed").as_double();
  minimum_yaw_speed_ = get_parameter("minimum_yaw_speed").as_double();
  maximum_yaw_speed_ = get_parameter("maximum_yaw_speed").as_double();
  frame_timeout_sec_ = get_parameter("frame_timeout_sec").as_double();
  publish_rate_hz_ = get_parameter("publish_rate_hz").as_double();
  invert_roll_ = get_parameter("invert_roll").as_bool();
  invert_pitch_ = get_parameter("invert_pitch").as_bool();
  invert_yaw_ = get_parameter("invert_yaw").as_bool();

  auto valid_channel = [](int channel) {return channel >= 1 && channel <= 16;};
  if (device_.empty() || output_topic_.empty() || baud_rate_ <= 0 || baud_rate_ > 4000000 ||
    !std::isfinite(publish_rate_hz_) || !std::isfinite(frame_timeout_sec_) ||
    !std::isfinite(deadband_) || !std::isfinite(minimum_translation_speed_) ||
    !std::isfinite(maximum_translation_speed_) || !std::isfinite(minimum_yaw_speed_) ||
    !std::isfinite(maximum_yaw_speed_) || deadband_ < 0.0 || deadband_ >= 1.0 ||
    !valid_channel(roll_channel_) || !valid_channel(pitch_channel_) || !valid_channel(yaw_channel_) ||
    !valid_channel(translation_speed_channel_) || !valid_channel(yaw_speed_channel_) ||
    !valid_channel(enable_channel_) || !valid_channel(stand_up_channel_) ||
    !valid_channel(stand_down_channel_) || channel_min_ >= channel_center_ ||
    channel_center_ >= channel_max_ || pot_min_ >= pot_max_ || yaw_pot_min_ >= yaw_pot_max_ ||
    stand_up_channel_ == stand_down_channel_ || stand_up_channel_ == enable_channel_ ||
    stand_down_channel_ == enable_channel_ || stand_up_channel_ == roll_channel_ ||
    stand_up_channel_ == pitch_channel_ || stand_up_channel_ == yaw_channel_ ||
    stand_up_channel_ == translation_speed_channel_ || stand_up_channel_ == yaw_speed_channel_ ||
    stand_down_channel_ == roll_channel_ || stand_down_channel_ == pitch_channel_ ||
    stand_down_channel_ == yaw_channel_ || stand_down_channel_ == translation_speed_channel_ ||
    stand_down_channel_ == yaw_speed_channel_ || action_released_threshold_ < 0 ||
    !IsHeadlightChannelConfigurationValid(headlight_channel_, enable_channel_, roll_channel_,
      pitch_channel_, yaw_channel_, translation_speed_channel_, yaw_speed_channel_,
      stand_up_channel_, stand_down_channel_) || headlight_on_threshold_us_ < pwm_min_us_ ||
    headlight_on_threshold_us_ > pwm_max_us_ || headlight_debounce_frames_ < 1 ||
    headlight_debounce_frames_ > 100 || action_released_threshold_ < 0 ||
    action_pressed_threshold_ < 0 ||
    action_pressed_threshold_ > 2047 || action_released_threshold_ > 2047 ||
    action_pressed_threshold_ >= action_released_threshold_ ||
    action_debounce_frames_ < 1 || action_debounce_frames_ > 100 ||
    pwm_min_us_ >= pwm_center_us_ || pwm_center_us_ >= pwm_max_us_ || publish_rate_hz_ <= 0.0 ||
    frame_timeout_sec_ <= 0.0 || minimum_translation_speed_ < 0.0 || minimum_yaw_speed_ < 0.0 ||
    maximum_translation_speed_ < minimum_translation_speed_ ||
    maximum_yaw_speed_ < minimum_yaw_speed_)
  {
    throw std::invalid_argument("Invalid CRSF receiver parameters; check channel numbers, calibration and limits");
  }

  cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(output_topic_, 10);
  stand_up_pub_ = create_publisher<std_msgs::msg::Empty>("/elrs/stand_up", 10);
  stand_down_pub_ = create_publisher<std_msgs::msg::Empty>("/elrs/stand_down", 10);
  headlight_pub_ = create_publisher<std_msgs::msg::Bool>("/elrs/headlight_enabled", 10);
  timer_ = create_wall_timer(
    std::chrono::duration<double>(1.0 / publish_rate_hz_),
    std::bind(&CrsfReceiverNode::TimerCallback, this));

  RCLCPP_INFO(
    get_logger(), "CRSF receiver reading %s at %d baud; commands publish to %s",
    device_.c_str(), baud_rate_, output_topic_.c_str());
  RCLCPP_INFO(
    get_logger(),
    "CRSF channel map: roll=CH%d pitch=CH%d yaw=CH%d translation-speed=CH%d yaw-speed=CH%d enable=CH%d stand-up=CH%d stand-down=CH%d",
    roll_channel_, pitch_channel_, yaw_channel_, translation_speed_channel_, yaw_speed_channel_,
    enable_channel_, stand_up_channel_, stand_down_channel_);
}

CrsfReceiverNode::~CrsfReceiverNode()
{
  CloseSerial();
}

void CrsfReceiverNode::DeclareParameters()
{
  declare_parameter("device", std::string("/dev/ttyTHS1"));
  declare_parameter("baud_rate", 420000);
  declare_parameter("output_topic", std::string("/cmd_vel_elrs"));
  declare_parameter("publish_rate_hz", 50.0);
  declare_parameter("frame_timeout_sec", 0.25);
  declare_parameter("roll_channel", 1);
  declare_parameter("pitch_channel", 2);
  declare_parameter("yaw_channel", 3);
  declare_parameter("translation_speed_channel", 6);
  declare_parameter("yaw_speed_channel", 4);
  declare_parameter("enable_channel", 5);
  declare_parameter("stand_up_channel", 7);
  declare_parameter("stand_down_channel", 8);
  declare_parameter("headlight_channel", 9);
  declare_parameter("headlight_on_threshold_us", 1500);
  declare_parameter("channel_min", 172);
  declare_parameter("channel_center", 992);
  declare_parameter("channel_max", 1811);
  declare_parameter("pot_min", 172);
  declare_parameter("pot_max", 1811);
  declare_parameter("yaw_pot_min", 172);
  declare_parameter("yaw_pot_max", 1811);
  declare_parameter("pwm_min_us", 988);
  declare_parameter("pwm_center_us", 1500);
  declare_parameter("pwm_max_us", 2012);
  declare_parameter("enable_high_threshold", 1500);
  declare_parameter("action_pressed_threshold", 400);
  declare_parameter("action_released_threshold", 1500);
  declare_parameter("action_debounce_frames", 3);
  declare_parameter("headlight_debounce_frames", 3);
  declare_parameter("deadband", 0.05);
  declare_parameter("minimum_translation_speed", 0.0);
  declare_parameter("maximum_translation_speed", 0.8);
  declare_parameter("minimum_yaw_speed", 0.25);
  declare_parameter("maximum_yaw_speed", 1.0);
  declare_parameter("invert_roll", true);
  declare_parameter("invert_pitch", false);
  declare_parameter("invert_yaw", true);
}

bool CrsfReceiverNode::OpenSerial()
{
  serial_fd_ = open(device_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (serial_fd_ < 0) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "Cannot open %s: %s", device_.c_str(), std::strerror(errno));
    return false;
  }

  termios2 options{};
  if (ioctl(serial_fd_, TCGETS2, &options) != 0) {
    RCLCPP_ERROR(get_logger(), "TCGETS2(%s) failed: %s", device_.c_str(), std::strerror(errno));
    CloseSerial();
    return false;
  }
  options.c_iflag &= static_cast<tcflag_t>(
    ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON | IXOFF | IXANY | INPCK | IGNPAR));
  options.c_oflag &= static_cast<tcflag_t>(~OPOST);
  options.c_lflag &= static_cast<tcflag_t>(~(ECHO | ECHONL | ICANON | ISIG | IEXTEN));
  options.c_cflag &= static_cast<tcflag_t>(~(CSIZE | PARENB | CSTOPB | CBAUD));
#ifdef CRTSCTS
  options.c_cflag &= static_cast<tcflag_t>(~CRTSCTS);
#endif
  options.c_cflag |= static_cast<tcflag_t>(CS8 | CLOCAL | CREAD | BOTHER);
  options.c_cc[VMIN] = 0;
  options.c_cc[VTIME] = 0;
  options.c_ispeed = static_cast<speed_t>(baud_rate_);
  options.c_ospeed = static_cast<speed_t>(baud_rate_);
  if (ioctl(serial_fd_, TCSETS2, &options) != 0) {
    RCLCPP_ERROR(get_logger(), "Could not configure UART %s: %s", device_.c_str(), std::strerror(errno));
    CloseSerial();
    return false;
  }
  RCLCPP_INFO(get_logger(), "Opened CRSF UART %s at %d baud", device_.c_str(), baud_rate_);
  return true;
}

void CrsfReceiverNode::CloseSerial()
{
  if (serial_fd_ >= 0) {
    close(serial_fd_);
    serial_fd_ = -1;
  }
  decoder_.Reset();
  ResetActionButtons();
}

void CrsfReceiverNode::ReadSerial()
{
  if (serial_fd_ < 0 && !OpenSerial()) {
    return;
  }

  std::array<std::uint8_t, kReadBufferSize> bytes{};
  const ssize_t count = read(serial_fd_, bytes.data(), bytes.size());
  if (count > 0) {
    decoder_.Feed(bytes.data(), static_cast<std::size_t>(count), [this](const CrsfChannels & frame) {
      const auto now = std::chrono::steady_clock::now();
      if (have_frame_ && std::chrono::duration<double>(now - last_frame_time_).count() > frame_timeout_sec_) {
        ResetActionButtons();
      }
      channels_ = frame.values;
      last_frame_time_ = now;
      have_frame_ = true;
      ProcessActionFrame(channels_);
    });
  } else if (count < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
    RCLCPP_WARN(get_logger(), "CRSF UART read failed: %s", std::strerror(errno));
    CloseSerial();
  }
}

double CrsfReceiverNode::AxisValue(std::size_t channel, bool inverted) const
{
  return NormalizeAxis(channels_[channel], channel_min_, channel_center_, channel_max_, deadband_, inverted);
}

double CrsfReceiverNode::SpeedCap(std::size_t channel, int pot_min, int pot_max, double minimum, double maximum) const
{
  return MapSpeedCap(channels_[channel], pot_min, pot_max, minimum, maximum);
}

void CrsfReceiverNode::ResetActionButtons()
{
  posture_action_gate_.Reset();
}

void CrsfReceiverNode::ProcessActionFrame(const std::array<std::uint16_t, 16> & channels)
{
  const auto action = posture_action_gate_.Update(
    channels[static_cast<std::size_t>(stand_up_channel_ - 1)],
    channels[static_cast<std::size_t>(stand_down_channel_ - 1)],
    IsRemoteEnabled(channels[static_cast<std::size_t>(enable_channel_ - 1)], enable_high_threshold_),
    action_pressed_threshold_, action_released_threshold_,
    static_cast<std::size_t>(action_debounce_frames_));

  const bool headlight_candidate = IsHeadlightOn(
    channels[static_cast<std::size_t>(headlight_channel_ - 1)], channel_min_, channel_center_,
    channel_max_, pwm_min_us_, pwm_center_us_, pwm_max_us_, headlight_on_threshold_us_);
  const bool frame_fresh = have_frame_ && std::chrono::duration<double>(
    std::chrono::steady_clock::now() - last_frame_time_).count() <= frame_timeout_sec_;
  const bool remote_enabled = IsRemoteEnabled(
    channels[static_cast<std::size_t>(enable_channel_ - 1)], enable_high_threshold_);
  if (!frame_fresh || !remote_enabled) {
    headlight_gate_.Seed(headlight_candidate);
    return;
  }
  const bool headlight_edge = headlight_gate_.Update(
    headlight_candidate, static_cast<std::size_t>(headlight_debounce_frames_));
  if (headlight_edge) {
    headlight_position_ = headlight_gate_.Position();
    std_msgs::msg::Bool msg;
    msg.data = headlight_position_;
    headlight_pub_->publish(msg);
  }

  if (action == PostureAction::ConflictingPresses) {
    RCLCPP_WARN(get_logger(), "Both ELRS posture buttons pressed together; ignoring action");
  } else if (action == PostureAction::StandUp) {
    stand_up_pub_->publish(std_msgs::msg::Empty{});
    RCLCPP_INFO(get_logger(), "ELRS StandUp button press event published");
  } else if (action == PostureAction::StandDown) {
    stand_down_pub_->publish(std_msgs::msg::Empty{});
    RCLCPP_INFO(get_logger(), "ELRS StandDown button press event published");
  }
}

void CrsfReceiverNode::PublishStop()
{
  if (stop_sent_) {
    return;
  }
  cmd_pub_->publish(geometry_msgs::msg::Twist{});
  stop_sent_ = true;
  RCLCPP_INFO(get_logger(), "ELRS input disabled or stale; publishing stop and allowing mux failover");
}

void CrsfReceiverNode::TimerCallback()
{
  ReadSerial();

  if (!have_frame_) {
    ResetActionButtons();
    PublishStop();
    return;
  }

  const double frame_age = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - last_frame_time_).count();
  const std::size_t enable_index = static_cast<std::size_t>(enable_channel_ - 1);
  const auto ch1_raw = channels_[static_cast<std::size_t>(roll_channel_ - 1)];
  const auto ch2_raw = channels_[static_cast<std::size_t>(pitch_channel_ - 1)];
  const auto ch3_raw = channels_[static_cast<std::size_t>(yaw_channel_ - 1)];
  const auto translation_speed_raw = channels_[static_cast<std::size_t>(translation_speed_channel_ - 1)];
  const auto yaw_speed_raw = channels_[static_cast<std::size_t>(yaw_speed_channel_ - 1)];
  const auto enable_raw = channels_[enable_index];
  const auto stand_up_raw = channels_[static_cast<std::size_t>(stand_up_channel_ - 1)];
  const auto stand_down_raw = channels_[static_cast<std::size_t>(stand_down_channel_ - 1)];
  const auto pwm = [this](std::uint16_t raw) {
    return static_cast<int>(std::lround(RawToPwmUs(
      raw, channel_min_, channel_center_, channel_max_,
      pwm_min_us_, pwm_center_us_, pwm_max_us_)));
  };

  RCLCPP_INFO_THROTTLE(
    get_logger(), *get_clock(), 1000,
    "CRSF CH%d=%dus CH%d=%dus CH%d=%dus translation-speed CH%d=%dus yaw-speed CH%d=%dus enable CH%d raw=%u (%dus) [%s] stand-up CH%d raw=%u (%dus) stand-down CH%d raw=%u (%dus) gate=%s",
    roll_channel_, pwm(ch1_raw), pitch_channel_, pwm(ch2_raw), yaw_channel_, pwm(ch3_raw),
    translation_speed_channel_, pwm(translation_speed_raw), yaw_speed_channel_, pwm(yaw_speed_raw),
    enable_channel_, static_cast<unsigned int>(enable_raw), pwm(enable_raw),
    IsRemoteEnabled(enable_raw, enable_high_threshold_) ? "ENABLED" : "DISABLED",
    stand_up_channel_, static_cast<unsigned int>(stand_up_raw), pwm(stand_up_raw),
    stand_down_channel_, static_cast<unsigned int>(stand_down_raw), pwm(stand_down_raw),
    posture_action_gate_.IsArmed() ? "ARMED" : "DISARMED");

  const bool elrs_enabled = frame_age <= frame_timeout_sec_ &&
    IsRemoteEnabled(enable_raw, enable_high_threshold_);
  if (!elrs_enabled) {
    ResetActionButtons();
    headlight_gate_.Seed(IsHeadlightOn(
      channels_[static_cast<std::size_t>(headlight_channel_ - 1)], channel_min_, channel_center_,
      channel_max_, pwm_min_us_, pwm_center_us_, pwm_max_us_, headlight_on_threshold_us_));
    enabled_logged_ = false;
    PublishStop();
    return;
  }
  if (!enabled_logged_) {
    RCLCPP_INFO(
      get_logger(), "ELRS input ENABLED; publishing %s", output_topic_.c_str());
    enabled_logged_ = true;
  }

  const std::size_t roll_index = static_cast<std::size_t>(roll_channel_ - 1);
  const std::size_t pitch_index = static_cast<std::size_t>(pitch_channel_ - 1);
  const std::size_t yaw_index = static_cast<std::size_t>(yaw_channel_ - 1);
  const std::size_t translation_index = static_cast<std::size_t>(translation_speed_channel_ - 1);
  const std::size_t yaw_speed_index = static_cast<std::size_t>(yaw_speed_channel_ - 1);

  const double translation_cap = SpeedCap(
    translation_index, pot_min_, pot_max_, minimum_translation_speed_, maximum_translation_speed_);
  const double yaw_cap = SpeedCap(
    yaw_speed_index, yaw_pot_min_, yaw_pot_max_, minimum_yaw_speed_, maximum_yaw_speed_);
  const double pitch = AxisValue(pitch_index, invert_pitch_);
  const double roll = AxisValue(roll_index, invert_roll_);

  geometry_msgs::msg::Twist command;
  command.linear.x = pitch * translation_cap;
  command.linear.y = roll * translation_cap;
  const double planar_speed = std::hypot(command.linear.x, command.linear.y);
  if (planar_speed > translation_cap && planar_speed > 0.0) {
    const double scale = translation_cap / planar_speed;
    command.linear.x *= scale;
    command.linear.y *= scale;
  }
  command.angular.z = AxisValue(yaw_index, invert_yaw_) * yaw_cap;

  cmd_pub_->publish(command);
  stop_sent_ = false;
}

}  // namespace go2_elrs
