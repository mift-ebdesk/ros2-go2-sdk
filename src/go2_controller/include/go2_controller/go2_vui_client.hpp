#pragma once

#include <rclcpp/rclcpp.hpp>
#include <unitree_api/msg/request.hpp>
#include <unitree_api/msg/response.hpp>

#include <functional>
#include <string>

namespace go2_controller
{

class Go2VuiClient
{
public:
  using ResponseCallback = std::function<void(bool, int)>;

  explicit Go2VuiClient(rclcpp::Node * node);
  bool SetBrightness(int level);
  void GetBrightness(ResponseCallback callback);

private:
  void HandleResponse(const unitree_api::msg::Response::SharedPtr response);

  rclcpp::Node * node_;
  rclcpp::Publisher<unitree_api::msg::Request>::SharedPtr request_pub_;
  rclcpp::Subscription<unitree_api::msg::Response>::SharedPtr response_sub_;
  ResponseCallback get_callback_;
  rclcpp::Time get_sent_at_{0, 0, RCL_ROS_TIME};
};

}  // namespace go2_controller
