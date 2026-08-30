#include "has_core/topics/CommandSubNode.h"

namespace has
{

CommandSubNode::CommandSubNode() : common::ManagedNode("command_sub_node")
{
    RCLCPP_DEBUG(this->get_logger(), "CommandSubNode has been started.");

    CreateAllSubscription();
    CreateAllPublisher();
}

void CommandSubNode::CreateAllSubscription()
{
    // 创建订阅器，订阅算法模块的控制命令
    command_subscription_ = this->create_subscription<autoware_msgs::msg::Command>(
        "/command", 10,
        std::bind(&CommandSubNode::OnCommand, this, std::placeholders::_1));
}

void CommandSubNode::CreateAllPublisher()
{
    // 创建发布器，发布给仿真模块的控制命令
    control_command_publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("/algo/cmd", 10);
}

void CommandSubNode::OnCommand(const autoware_msgs::msg::Command::SharedPtr msg)
{
    // 将 autoware_msgs::msg::Command 转换为 geometry_msgs::msg::Twist
    geometry_msgs::msg::Twist twist;
    twist.linear.x = msg->speed;
    twist.angular.z = msg->angle;

    // 发布给仿真模块
    control_command_publisher_->publish(twist);
}

} // namespace has
