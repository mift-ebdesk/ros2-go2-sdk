#include "go2_controller/go2_cmd_vel_bridge.hpp"

#include <chrono>
#include <thread>

namespace go2_controller
{

static constexpr double kModeChangeCooldownSec = 2.0;
static constexpr auto kPostureCommandLockout = std::chrono::seconds(5);
static constexpr int kButtonStart = 7;
static constexpr int kButtonSelect = 6;
static constexpr int kButtonStandUp = 3;
static constexpr int kButtonStandDown = 0;
static constexpr int kButtonHello = 2;
static constexpr int kButtonContent = 1;

Go2CmdVelBridge::Go2CmdVelBridge(rclcpp::Node * node)
: node_(node),
  sport_client_(node),
  last_general_action_time_(node->now()),
  joy_enabled_(false),
  stop_move_on_shutdown_(node->declare_parameter<bool>("stop_move_on_shutdown", true))
{
    cmd_vel_sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel_out", 10,
        [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
            CmdVelCallback(msg);
        });

    joy_cmd_sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel_joy_raw", 10,
        [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
            JoyCmdCallback(msg);
        });
    joy_mux_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel_joy", 10);

    joy_sub_ = node_->create_subscription<sensor_msgs::msg::Joy>(
        "/joy", 10,
        [this](const sensor_msgs::msg::Joy::SharedPtr msg) {
            JoyCallback(msg);
        });

    elrs_stand_up_sub_ = node_->create_subscription<std_msgs::msg::Empty>(
        "/elrs/stand_up", 10,
        [this](const std_msgs::msg::Empty::ConstSharedPtr) {
            HandleStandUp();
        });
    elrs_stand_down_sub_ = node_->create_subscription<std_msgs::msg::Empty>(
        "/elrs/stand_down", 10,
        [this](const std_msgs::msg::Empty::ConstSharedPtr) {
            HandleStandDown();
        });

    if (stop_move_on_shutdown_) {
        pre_shutdown_handle_ = node_->get_node_base_interface()->get_context()->add_pre_shutdown_callback(
            [this]() {OnPreShutdown();});
        has_pre_shutdown_handle_ = true;
    }

    RCLCPP_INFO(node_->get_logger(), "Joystick mode: DISABLED (navigation active)");
}

Go2CmdVelBridge::~Go2CmdVelBridge()
{
    if (has_pre_shutdown_handle_) {
        node_->get_node_base_interface()->get_context()->remove_pre_shutdown_callback(
            pre_shutdown_handle_);
    }
}

void Go2CmdVelBridge::SendStopMove()
{
    unitree_api::msg::Request req;
    sport_client_.StopMove(req);
}

void Go2CmdVelBridge::OnPreShutdown()
{
    // Runs in rclcpp's signal handling thread: no exceptions, minimal work.
    // Idempotent: systemd and ros2 launch may both deliver SIGINT.
    if (stop_move_sent_.exchange(true)) {
        return;
    }
    bool motion_commanded = false;
    {
        std::lock_guard<std::mutex> lock(stop_mutex_);
        motion_commanded = stop_policy_.ConsumeStopRequest();
    }
    if (!motion_commanded) {
        return;
    }
    RCLCPP_INFO(node_->get_logger(), "Motion was last commanded; sending StopMove on shutdown");
    try {
        for (int attempt = 0; attempt < 3; ++attempt) {
            SendStopMove();
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    } catch (const std::exception & exception) {
        RCLCPP_ERROR(node_->get_logger(), "StopMove on shutdown failed: %s", exception.what());
    }
}

void Go2CmdVelBridge::SendZeroVelocity()
{
    joy_mux_pub_->publish(geometry_msgs::msg::Twist{});
}

void Go2CmdVelBridge::CmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
    {
        std::lock_guard<std::mutex> lock(stop_mutex_);
        stop_policy_.NoteVelocity(msg->linear.x, msg->linear.y, msg->angular.z);
    }
    unitree_api::msg::Request req;
    sport_client_.Move(req, msg->linear.x, msg->linear.y, msg->angular.z);
}

void Go2CmdVelBridge::JoyCmdCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
    if (joy_enabled_) {
        joy_mux_pub_->publish(*msg);
    }
}

bool Go2CmdVelBridge::ConsumeGeneralActionCooldown()
{
    const auto now = node_->now();
    if ((now - last_general_action_time_).seconds() < kModeChangeCooldownSec) {
        RCLCPP_WARN(node_->get_logger(), "Sport action ignored by %.1f-second cooldown",
            kModeChangeCooldownSec);
        return false;
    }
    last_general_action_time_ = now;
    return true;
}

void Go2CmdVelBridge::HandleStandUp()
{
    if (!posture_command_guard_.TryAcquire()) {
        RCLCPP_WARN(node_->get_logger(),
            "StandUp command ignored by %.1f-second posture lockout",
            std::chrono::duration<double>(kPostureCommandLockout).count());
        return;
    }

    unitree_api::msg::Request req;
    sport_client_.StandUp(req);
    if (balance_stand_timer_) {
        balance_stand_timer_->cancel();
    }
    balance_stand_timer_ = node_->create_wall_timer(
        std::chrono::milliseconds(2000),
        [this]() {
            unitree_api::msg::Request balance_req;
            sport_client_.BalanceStand(balance_req);
            RCLCPP_INFO(node_->get_logger(), "BalanceStand command sent (auto after StandUp)");
            balance_stand_timer_->cancel();
        });
    RCLCPP_INFO(node_->get_logger(), "StandUp command sent");
}

void Go2CmdVelBridge::HandleStandDown()
{
    if (balance_stand_timer_) {
        balance_stand_timer_->cancel();
        balance_stand_timer_.reset();
    }
    if (!posture_command_guard_.TryAcquire()) {
        RCLCPP_WARN(node_->get_logger(),
            "StandDown command ignored by %.1f-second posture lockout",
            std::chrono::duration<double>(kPostureCommandLockout).count());
        return;
    }
    unitree_api::msg::Request req;
    sport_client_.StandDown(req);
    RCLCPP_INFO(node_->get_logger(), "StandDown command sent");
}

void Go2CmdVelBridge::HandleHello()
{
    if (!ConsumeGeneralActionCooldown()) {
        return;
    }
    unitree_api::msg::Request req;
    sport_client_.Hello(req);
    RCLCPP_INFO(node_->get_logger(), "Hello command sent");
}

void Go2CmdVelBridge::HandleContent()
{
    if (!ConsumeGeneralActionCooldown()) {
        return;
    }
    unitree_api::msg::Request req;
    sport_client_.Content(req);
    RCLCPP_INFO(node_->get_logger(), "Content command sent");
}

void Go2CmdVelBridge::JoyCallback(const sensor_msgs::msg::Joy::SharedPtr msg)
{
    if (prev_buttons_.size() != msg->buttons.size()) {
        prev_buttons_.assign(msg->buttons.size(), 0);
    }

    if (msg->buttons.size() > kButtonStart && msg->buttons[kButtonStart] == 1 && prev_buttons_[kButtonStart] == 0) {
        if (!joy_enabled_) {
            joy_enabled_ = true;
            SendZeroVelocity();
            RCLCPP_INFO(node_->get_logger(), "Joystick mode: ENABLED (navigation paused)");
        }
    }
    if (msg->buttons.size() > kButtonSelect && msg->buttons[kButtonSelect] == 1 && prev_buttons_[kButtonSelect] == 0) {
        if (joy_enabled_) {
            joy_enabled_ = false;
            SendZeroVelocity();
            RCLCPP_INFO(node_->get_logger(), "Joystick mode: DISABLED (navigation active)");
        }
    }

    if (msg->buttons.size() > kButtonStandUp && msg->buttons[kButtonStandUp] == 1 && prev_buttons_[kButtonStandUp] == 0) {
        HandleStandUp();
    }
    if (msg->buttons.size() > kButtonStandDown && msg->buttons[kButtonStandDown] == 1 && prev_buttons_[kButtonStandDown] == 0) {
        HandleStandDown();
    }
    if (msg->buttons.size() > kButtonHello && msg->buttons[kButtonHello] == 1 && prev_buttons_[kButtonHello] == 0) {
        HandleHello();
    }
    if (msg->buttons.size() > kButtonContent && msg->buttons[kButtonContent] == 1 && prev_buttons_[kButtonContent] == 0) {
        HandleContent();
    }

    prev_buttons_.assign(msg->buttons.begin(), msg->buttons.end());
}

}
