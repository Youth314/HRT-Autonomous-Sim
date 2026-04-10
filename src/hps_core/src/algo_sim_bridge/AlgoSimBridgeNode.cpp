#include "hps_core/algo_sim_bridge/AlgoSimBridgeNode.h"

namespace hps
{

AlgoSimBridgeNode::AlgoSimBridgeNode() : Node("algo_sim_bridge_node")
{
    RCLCPP_INFO(this->get_logger(), "AlgoSimBridgeNode has been started.");
    
    CreateAllSubscription();
    CreateAllPublisher();
}

void AlgoSimBridgeNode::CreateAllSubscription()
{
    // 创建订阅器，订阅算法模块的控制命令
    command_subscription_ = this->create_subscription<autoware_msgs::msg::Command>(
        "/command", 10,
        std::bind(&AlgoSimBridgeNode::OnCommand, this, std::placeholders::_1));

}

void AlgoSimBridgeNode::CreateAllPublisher()
{
    // 创建发布器，发布给仿真模块的控制命令
    control_command_publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("/algo/cmd", 10);
}

void AlgoSimBridgeNode::OnCommand(const autoware_msgs::msg::Command::SharedPtr msg)
{
    // 将 autoware_msgs::msg::Command 转换为 geometry_msgs::msg::Twist
    geometry_msgs::msg::Twist twist;
    twist.linear.x = msg->speed;
    twist.angular.z = msg->angle;

    // 发布给仿真模块
    control_command_publisher_->publish(twist);
}

















} // namespace hps