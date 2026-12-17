#include "go2_controller/go2_vui_client.hpp"

#include "go2_controller/go2_types.hpp"

#include <nlohmann/json.hpp>

#include <chrono>
#include <utility>

namespace go2_controller
{

Go2VuiClient::Go2VuiClient(rclcpp::Node * node)
: node_(node)
{
  request_pub_ = node_->create_publisher<unitree_api::msg::Request>("/api/vui/request", 10);
  response_sub_ = node_->create_subscription<unitree_api::msg::Response>(
    "/api/vui/response", 10,
    std::bind(&Go2VuiClient::HandleResponse, this, std::placeholders::_1));
}

bool Go2VuiClient::SetBrightness(int level)
{
  if (level < 0 || level > 10) {
    RCLCPP_WARN(node_->get_logger(), "Ignoring out-of-range headlight brightness %d (valid: 0-10)", level);
    return false;
  }

  unitree_api::msg::Request request;
  request.header.identity.api_id = VUI_API_SET_BRIGHTNESS;
  request.parameter = nlohmann::json{{"brightness", level}}.dump();
  request_pub_->publish(request);
  return true;
}

void Go2VuiClient::GetBrightness(ResponseCallback callback)
{
  constexpr auto kResponseTimeout = std::chrono::seconds(3);
  if (get_callback_) {
    if ((node_->now() - get_sent_at_).seconds() <= kResponseTimeout.count()) {
      return;
    }
    get_callback_(false, 0);
    get_callback_ = {};
  }
  get_callback_ = std::move(callback);
  get_sent_at_ = node_->now();

  unitree_api::msg::Request request;
  request.header.identity.api_id = VUI_API_GET_BRIGHTNESS;
  request.parameter = "{}";
  request_pub_->publish(request);
}

void Go2VuiClient::HandleResponse(const unitree_api::msg::Response::SharedPtr response)
{
  if (!get_callback_ || response->header.identity.api_id != VUI_API_GET_BRIGHTNESS) {
    return;
  }

  constexpr auto kResponseTimeout = std::chrono::seconds(3);
  if ((node_->now() - get_sent_at_).seconds() > kResponseTimeout.count()) {
    get_callback_(false, 0);
    get_callback_ = {};
    return;
  }

  if (response->header.status.code != 0) {
    get_callback_(false, 0);
    get_callback_ = {};
    return;
  }

  try {
    const auto payload = nlohmann::json::parse(response->data);
    const auto & brightness = payload.at("brightness");
    if (!brightness.is_number_integer()) {
      get_callback_(false, 0);
      get_callback_ = {};
      return;
    }
    const int level = brightness.get<int>();
    const bool valid = level >= 0 && level <= 10;
    get_callback_(valid, level);
  } catch (const nlohmann::json::exception &) {
    get_callback_(false, 0);
  }
  get_callback_ = {};
}

}  // namespace go2_controller
