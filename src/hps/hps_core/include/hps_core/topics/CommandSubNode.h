#pragma once

#include <autoware_msgs/msg/command.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/subscription.hpp>

#include "hps_core/common/ManagedNode.hpp"

namespace hps
{

// 这个节点负责将算法模块的 /command 转接为仿真模块使用的 /algo/cmd
class CommandSubNode : public common::ManagedNode
{
public:
    CommandSubNode();
    ~CommandSubNode() override = default;

private:
    void CreateAllSubscription();
    void CreateAllPublisher();

    // 转接说明：
    // 算法模块话题 | 算法模块消息格式 | 仿真模块话题 | 仿真模块消息格式 | 方向
    // /command     | autoware_msgs::msg::Command | /algo/cmd | geometry_msgs::msg::Twist | algo -> sim
    rclcpp::Subscription<autoware_msgs::msg::Command>::SharedPtr command_subscription_;
    void OnCommand(const autoware_msgs::msg::Command::SharedPtr msg);
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr control_command_publisher_;
};

} // namespace hps
