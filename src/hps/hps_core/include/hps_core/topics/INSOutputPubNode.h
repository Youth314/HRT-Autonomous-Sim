#pragma once

#include <string>
#include <mutex>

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
    void OnPublishTimer();
    void PublishFromOdom(const nav_msgs::msg::Odometry::SharedPtr msg);
    bool LoadGeodeticConfig();
    
    // 发布 INSOutput 消息
    rclcpp::Publisher<ins_msgs::msg::INSOutput>::SharedPtr ins_output_publisher_;
    rclcpp::TimerBase::SharedPtr publish_timer_;

    int publish_rate_hz_ = 10; // 发布频率参数
    std::string publish_mode_ = "Timer"; // 发布模式参数（Trigger/Timer）

    double reference_latitude_deg_ = 35.0;
    double reference_longitude_deg_ = 122.0;
    double reference_altitude_m_ = 0.0;
    double earth_radius_m_ = 6378137.0;

    std::mutex odom_mutex_;
    nav_msgs::msg::Odometry::SharedPtr latest_odom_msg_;
    bool has_latest_odom_ = false;
};

} // namespace hps
