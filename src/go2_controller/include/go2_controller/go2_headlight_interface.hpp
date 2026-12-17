#pragma once

#include "go2_controller/go2_vui_client.hpp"

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int32.hpp>

#include <memory>
#include <optional>

namespace go2_controller
{

class Go2HeadlightInterface
{
public:
  explicit Go2HeadlightInterface(rclcpp::Node * node);

private:
  void CommandBrightness(int level);
  void CommandEnabled(bool enabled);

  rclcpp::Node * node_;
  Go2VuiClient vui_client_;
  int on_level_;
  int off_level_;
  std::optional<bool> enabled_state_;

  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr brightness_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr enabled_pub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr brightness_command_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enabled_command_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr elrs_enabled_sub_;
  rclcpp::TimerBase::SharedPtr get_timer_;
};

}  // namespace go2_controller
