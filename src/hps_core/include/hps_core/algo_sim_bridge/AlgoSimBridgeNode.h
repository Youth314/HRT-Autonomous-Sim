#pragma once

#include <rclcpp/rclcpp.hpp>

#include <autoware_msgs/msg/command.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/subscription.hpp>

namespace hps
{

// 这个节点负责桥接算法模块和仿真模块的 ros2 信息
class AlgoSimBridgeNode : public rclcpp::Node
{
public:
    AlgoSimBridgeNode();
    ~AlgoSimBridgeNode() override = default;
    
private:
    void CreateAllSubscription();
    void CreateAllPublisher();
    // 桥接说明：
    // 算法模块话题 | 算法模块消息格式 | 仿真模块话题 | 仿真模块消息格式 | 方向

    // /command: autoware_msgs::msg::Command
    // /algo/cmd: geometry_msgs::msg::Twist
    // algo -> sim
    rclcpp::Subscription<autoware_msgs::msg::Command>::SharedPtr command_subscription_;
    void OnCommand(const autoware_msgs::msg::Command::SharedPtr msg);
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr control_command_publisher_;


};

} // namespace hps