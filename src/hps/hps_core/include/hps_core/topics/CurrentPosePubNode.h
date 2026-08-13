#pragma once

#include <string>
#include <mutex>

#include <rclcpp/subscription.hpp>
#include <rclcpp/time.hpp>

#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <tf2/LinearMath/Transform.h>

#include "hps_core/common/ManagedNode.hpp"

#include "hps_core/common/NoiseModel.hpp"
#include "hps_core/common/DelayConfig.hpp"
#include "hps_core/common/DelayedPublisher.hpp"

namespace hps
{

// 这个节点负责发布 /current_pose
class CurrentPosePubNode : public common::ManagedNode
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

    // 全局 RESET：重读 world->map 变换。
    void OnReset() override;

    // 噪声配置（config/current_pose_pub.yaml 的 noise 段）
    void LoadNoiseConfig();
    std::string noise_mode_ = "none"; // 噪声模式（none/normal）
    double noise_stddev_x_ = 0.0; // map 系 x 位置噪声标准差（m）
    double noise_stddev_y_ = 0.0; // map 系 y 位置噪声标准差（m）
    double noise_stddev_yaw_ = 0.0; // 航向噪声标准差（rad）
    common::SeedableGaussian noise_rng_; // 噪声采样器（按配置 seed 播种）

    // 输出延迟（config/current_pose_pub.yaml 的 delay 段）
    void LoadDelayConfig();
    common::DelayConfig delay_cfg_;
    common::DelayedPublisher<geometry_msgs::msg::PoseStamped> delay_pub_;

    int publish_rate_hz_ = 10; // 发布频率参数
    std::string topic_name_ = "/current_pose"; // 发布话题名参数

    std::mutex odom_mutex_;
    nav_msgs::msg::Odometry::SharedPtr latest_odom_msg_;
    bool has_latest_odom_ = false;

    rclcpp::Time last_published_stamp_;
    bool has_last_published_stamp_ = false;
};

} // namespace hps
