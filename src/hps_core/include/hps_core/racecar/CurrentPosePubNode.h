#pragma once

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/subscription.hpp>

#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <tf2/LinearMath/Transform.h>

namespace hps
{

// 这个节点负责桥接算法模块和仿真模块的 ros2 信息
class AlgoSimBridgeNode : public rclcpp::Node
{
public:
    AlgoSimBridgeNode();
    ~AlgoSimBridgeNode() override = default;
    
private:
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr current_pose_subscription_;
    void OnCurrentPose(const nav_msgs::msg::Odometry::SharedPtr msg);
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr current_pose_publisher_;
    
    // 从配置读取仿真坐标系到地图坐标系的变换
    tf2::Transform T_start_; // 仿真坐标系下的起始位姿（从配置文件读取）
    void SimToMapTransform();
};

} // namespace hps