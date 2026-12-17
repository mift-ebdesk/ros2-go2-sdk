#pragma once
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/empty.hpp>
#include <unitree_api/msg/request.hpp>
#include "go2_controller/go2_sport_client.hpp"
#include "go2_controller/posture_command_guard.hpp"
#include <vector>

namespace go2_controller
{

class Go2CmdVelBridge
{
public:
    explicit Go2CmdVelBridge(rclcpp::Node * node);

private:
    void CmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
    void JoyCmdCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
    void JoyCallback(const sensor_msgs::msg::Joy::SharedPtr msg);
    void SendZeroVelocity();
    bool ConsumeGeneralActionCooldown();
    void HandleStandUp();
    void HandleStandDown();
    void HandleHello();
    void HandleContent();

    rclcpp::Node * node_;
    Go2SportClient sport_client_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr joy_cmd_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr elrs_stand_up_sub_;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr elrs_stand_down_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr joy_mux_pub_;
    rclcpp::TimerBase::SharedPtr balance_stand_timer_;
    std::vector<int> prev_buttons_;
    rclcpp::Time last_general_action_time_;
    PostureCommandGuard posture_command_guard_;
    bool joy_enabled_;
};

}
