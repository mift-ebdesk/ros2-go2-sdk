#include "go2_controller/go2_headlight_interface.hpp"

#include <chrono>
#include <stdexcept>

namespace go2_controller
{

Go2HeadlightInterface::Go2HeadlightInterface(rclcpp::Node * node)
: node_(node), vui_client_(node),
  on_level_(node_->declare_parameter<int>("headlight_on_brightness_level", 8)),
  off_level_(node_->declare_parameter<int>("headlight_off_brightness_level", 0))
{
  if (on_level_ < 0 || on_level_ > 10 || off_level_ < 0 || off_level_ > 10) {
    throw std::invalid_argument("Headlight brightness parameters must be within 0-10");
  }

  brightness_pub_ = node_->create_publisher<std_msgs::msg::Int32>("/headlight/brightness", 10);
  enabled_pub_ = node_->create_publisher<std_msgs::msg::Bool>("/headlight/enabled", 10);
  brightness_command_sub_ = node_->create_subscription<std_msgs::msg::Int32>(
    "/headlight/brightness_command", 10,
    [this](const std_msgs::msg::Int32::SharedPtr msg) {CommandBrightness(msg->data);});
  enabled_command_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
    "/headlight/enabled_command", 10,
    [this](const std_msgs::msg::Bool::SharedPtr msg) {CommandEnabled(msg->data);});
  elrs_enabled_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
    "/elrs/headlight_enabled", 10,
    [this](const std_msgs::msg::Bool::SharedPtr msg) {CommandEnabled(msg->data);});
  get_timer_ = node_->create_wall_timer(
    std::chrono::seconds(2), [this]() {
      vui_client_.GetBrightness([this](bool valid, int level) {
        if (valid) {
          std_msgs::msg::Int32 state;
          state.data = level;
          brightness_pub_->publish(state);
          std_msgs::msg::Bool enabled;
          enabled.data = level > 0;
          enabled_pub_->publish(enabled);
          enabled_state_ = enabled.data;
        } else {
          RCLCPP_WARN(node_->get_logger(), "GetBrightness returned an invalid or stale response");
        }
      });
    });
}

void Go2HeadlightInterface::CommandBrightness(int level)
{
  if (level < 0 || level > 10) {
    RCLCPP_WARN(node_->get_logger(), "Ignoring out-of-range headlight brightness command %d", level);
    return;
  }
  if (vui_client_.SetBrightness(level)) {
    std_msgs::msg::Int32 state;
    state.data = level;
    brightness_pub_->publish(state);
    const bool enabled = level > 0;
    std_msgs::msg::Bool enabled_msg;
    enabled_msg.data = enabled;
    enabled_pub_->publish(enabled_msg);
    enabled_state_ = enabled;
  }
}

void Go2HeadlightInterface::CommandEnabled(bool enabled)
{
  if (enabled_state_ && *enabled_state_ == enabled) {
    return;
  }
  const int level = enabled ? on_level_ : off_level_;
  if (!vui_client_.SetBrightness(level)) {
    return;
  }
  std_msgs::msg::Int32 state;
  state.data = level;
  brightness_pub_->publish(state);
  std_msgs::msg::Bool enabled_msg;
  enabled_msg.data = enabled;
  enabled_pub_->publish(enabled_msg);
  enabled_state_ = enabled;
}

}  // namespace go2_controller
