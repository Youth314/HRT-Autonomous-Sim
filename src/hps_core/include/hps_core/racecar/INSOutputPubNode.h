#pragma once

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <ins_msgs/msg/ins_output.hpp>
#include <rclcpp/subscription.hpp>

namespace hps
{

class INSOutputPubNode : public rclcpp::Node
{
public:
    INSOutputPubNode();

private:
    // 订阅 Gazebo/sim 发布的 Odom 消息
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
    void OnOdom(const nav_msgs::msg::Odometry::SharedPtr msg);
    
    // 发布 INSOutput 消息
    rclcpp::Publisher<ins_msgs::msg::INSOutput>::SharedPtr ins_output_publisher_;
};

} // namespace hps
