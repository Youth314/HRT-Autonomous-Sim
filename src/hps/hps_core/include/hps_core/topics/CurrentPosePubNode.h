#pragma once

#include <string>
#include <mutex>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/subscription.hpp>

#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <tf2/LinearMath/Transform.h>

namespace hps
{

// 这个节点负责发布 /current_pose
class CurrentPosePubNode : public rclcpp::Node
{
public:
    CurrentPosePubNode();
    ~CurrentPosePubNode() override = default;
    
private:
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
    void OnOdom(const nav_msgs::msg::Odometry::SharedPtr msg);
    void OnPublishTimer();
    void PublishFromOdom(const nav_msgs::msg::Odometry::SharedPtr msg);
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr current_pose_publisher_;
    rclcpp::TimerBase::SharedPtr publish_timer_;
    
    // 从配置读取仿真坐标系到地图坐标系的变换
    tf2::Transform T_start_; // 仿真坐标系下的起始位姿（从配置文件读取）
    void SimToMapTransform();

    int publish_rate_hz_ = 10; // 发布频率参数
    std::string publish_mode_ = "Timer"; // 发布模式参数（Trigger/Timer）

    std::mutex odom_mutex_;
    nav_msgs::msg::Odometry::SharedPtr latest_odom_msg_;
    bool has_latest_odom_ = false;
};

} // namespace hps
