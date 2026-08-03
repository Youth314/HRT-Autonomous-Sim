#pragma once

#include <string>
#include <mutex>

#include "hps_core/common/ManagedNode.hpp"
#include <nav_msgs/msg/odometry.hpp>
#include <ins_msgs/msg/ins_output.hpp>
#include <rclcpp/subscription.hpp>

#include "hps_core/common/NoiseModel.hpp"

namespace hps
{

class INSOutputPubNode : public common::ManagedNode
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
    void LoadNoiseConfig(); // 读取噪声配置（ins_output_pub.yaml 的 noise 段）

    // 发布 INSOutput 消息
    rclcpp::Publisher<ins_msgs::msg::INSOutput>::SharedPtr ins_output_publisher_;
    rclcpp::TimerBase::SharedPtr publish_timer_;

    int publish_rate_hz_ = 10; // 发布频率参数
    std::string publish_mode_ = "Timer"; // 发布模式参数（Trigger/Timer）

    double reference_latitude_deg_ = 35.0;
    double reference_longitude_deg_ = 122.0;
    double reference_altitude_m_ = 0.0;
    double earth_radius_m_ = 6378137.0;

    // 噪声配置
    std::string noise_mode_ = "none"; // 噪声模式（none/normal）
    double noise_stddev_x_ = 0.0; // 位置噪声标准差（m，odom 系）
    double noise_stddev_y_ = 0.0;
    double noise_stddev_z_ = 0.0;
    double noise_stddev_vx_ = 0.0; // 线速度噪声标准差（m/s，odom 系）
    double noise_stddev_vy_ = 0.0;
    double noise_stddev_vz_ = 0.0;
    double noise_stddev_heading_deg_ = 0.0; // 航向噪声标准差（度）
    common::SeedableGaussian noise_rng_; // 噪声采样器（按配置 seed 播种）

    std::mutex odom_mutex_;
    nav_msgs::msg::Odometry::SharedPtr latest_odom_msg_;
    bool has_latest_odom_ = false;
};

} // namespace hps
