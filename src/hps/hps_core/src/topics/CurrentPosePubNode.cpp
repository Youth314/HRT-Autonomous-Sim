#include "hps_core/topics/CurrentPosePubNode.h"
#include "hps_core/common/TrackProvider.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <algorithm>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <yaml-cpp/yaml.h>

namespace hps
{
namespace
{

std::string NormalizePublishMode(const std::string& publish_mode_raw)
{
    std::string mode = publish_mode_raw;
    for (char& ch : mode)
    {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    if (mode == "trigger")
    {
        return "Trigger";
    }
    if (mode == "timer")
    {
        return "Timer";
    }
    return "";
}

} // namespace

CurrentPosePubNode::CurrentPosePubNode() : common::ManagedNode("current_pose_pub_node")
{
    RCLCPP_DEBUG(this->get_logger(), "CurrentPosePubNode has been started.");

    // 支持 Trigger / Timer 两种发布模式
    this->declare_parameter<int>("publish_rate", 10);
    this->declare_parameter<std::string>("publish_mode", "Timer");
    publish_rate_hz_ = this->get_parameter("publish_rate").as_int();
    publish_mode_ = NormalizePublishMode(this->get_parameter("publish_mode").as_string());

    if (publish_rate_hz_ <= 0)
    {
        RCLCPP_WARN(this->get_logger(), "Invalid publish_rate=%d, fallback to 10 Hz.", publish_rate_hz_);
        publish_rate_hz_ = 10;
    }
    if (publish_mode_.empty())
    {
        RCLCPP_WARN(this->get_logger(), "Invalid publish_mode, fallback to Timer.");
        publish_mode_ = "Timer";
    }
    
    SimToMapTransform(); // 从配置文件读取仿真坐标系到地图坐标系的变换
    LoadNoiseConfig(); // 读取噪声配置（current_pose_pub.yaml 的 noise 段）

    current_pose_publisher_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/current_pose", 10);
    odom_subscription_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/sim/odom", 10,
        std::bind(&CurrentPosePubNode::OnOdom, this, std::placeholders::_1));

    if (publish_mode_ == "Timer")
    {
        const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(1.0 / static_cast<double>(publish_rate_hz_)));
        publish_timer_ = this->create_wall_timer(period, std::bind(&CurrentPosePubNode::OnPublishTimer, this));
    }

    RCLCPP_INFO(this->get_logger(), "Using publish_mode=%s, publish_rate=%d Hz.",
        publish_mode_.c_str(), publish_rate_hz_);
}

void CurrentPosePubNode::OnOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    if (publish_mode_ == "Trigger")
    {
        PublishFromOdom(msg);
        return;
    }

    std::lock_guard<std::mutex> lock(odom_mutex_);
    latest_odom_msg_ = msg;
    has_latest_odom_ = true;
}

void CurrentPosePubNode::OnPublishTimer()
{
    nav_msgs::msg::Odometry::SharedPtr odom_msg;
    {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        if (!has_latest_odom_)
        {
            return;
        }
        odom_msg = latest_odom_msg_;
    }

    PublishFromOdom(odom_msg);
}

void CurrentPosePubNode::PublishFromOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    geometry_msgs::msg::PoseStamped poseStamped;
    poseStamped.header.stamp = msg->header.stamp;
    poseStamped.header.frame_id = "map";

    // Gazebo/sim 坐标系下的当前车体位姿
    tf2::Transform T_sim_current;

    tf2::Quaternion q_odom(
        msg->pose.pose.orientation.x,
        msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z,
        msg->pose.pose.orientation.w
    );

    tf2::Vector3 t_odom(
        msg->pose.pose.position.x,
        msg->pose.pose.position.y,
        msg->pose.pose.position.z
    );

    T_sim_current.setOrigin(t_odom);
    T_sim_current.setRotation(q_odom);

    // 先变到“起点车体视角”下（标准车体轴：x 前、y 左、z 上）
    tf2::Transform T_start_relative = this->T_start_.inverse() * T_sim_current;

    // 噪声注入：map 系位置 + 航向（normal 模式；stddev=0 的分量无影响）
    const bool noise_enabled = (this->noise_mode_ == "normal");

    // map 坐标约定：x 前、y 左、z 上
    poseStamped.pose.position.x = T_start_relative.getOrigin().x()
        + (noise_enabled ? this->noise_rng_.Sample(this->noise_stddev_x_) : 0.0);
    poseStamped.pose.position.y = T_start_relative.getOrigin().y()
        + (noise_enabled ? this->noise_rng_.Sample(this->noise_stddev_y_) : 0.0);

    // 业务约定：current_pose 的 position.z 填充 yaw 角（rad）
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    tf2::Matrix3x3(T_start_relative.getRotation()).getRPY(roll, pitch, yaw);
    poseStamped.pose.position.z = yaw
        + (noise_enabled ? this->noise_rng_.Sample(this->noise_stddev_yaw_) : 0.0);

    // 业务约定：orientation.xyz 填充角速度（rad/s），orientation.w 填充速度（m/s）
    poseStamped.pose.orientation.x = msg->twist.twist.angular.x;
    poseStamped.pose.orientation.y = msg->twist.twist.angular.y;
    poseStamped.pose.orientation.z = msg->twist.twist.angular.z;

    const auto& v = msg->twist.twist.linear;
    poseStamped.pose.orientation.w = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);

    current_pose_publisher_->publish(poseStamped);
}

void CurrentPosePubNode::LoadNoiseConfig()
{
    const std::string package_share = ament_index_cpp::get_package_share_directory("hps_core");
    const std::string config_path = package_share + "/config/current_pose_pub.yaml";

    YAML::Node root;
    try
    {
        root = YAML::LoadFile(config_path);
    }
    catch (const std::exception &e)
    {
        RCLCPP_WARN(this->get_logger(), "Failed to load %s (%s), noise disabled.",
            config_path.c_str(), e.what());
        return;
    }

    if (!root["noise"])
    {
        RCLCPP_INFO(this->get_logger(), "%s has no noise section, noise disabled.", config_path.c_str());
        return;
    }

    const auto noise = root["noise"];
    std::string mode = noise["mode"] ? noise["mode"].as<std::string>() : "none";
    for (char &ch : mode)
    {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    if (mode == "normal")
    {
        this->noise_mode_ = "normal";
    }
    else
    {
        if (mode != "none")
        {
            RCLCPP_WARN(this->get_logger(), "Invalid noise.mode=%s, fallback to none.", mode.c_str());
        }
        this->noise_mode_ = "none";
    }

    if (noise["stddev"])
    {
        const auto stddev = noise["stddev"];
        if (stddev["x"])
            this->noise_stddev_x_ = std::max(0.0, stddev["x"].as<double>());
        if (stddev["y"])
            this->noise_stddev_y_ = std::max(0.0, stddev["y"].as<double>());
        if (stddev["yaw"])
            this->noise_stddev_yaw_ = std::max(0.0, stddev["yaw"].as<double>());
    }

    // seed >= 0 时固定播种（噪声序列可复现），否则随机播种
    const int64_t seed = noise["seed"] ? noise["seed"].as<int64_t>() : -1;
    if (seed >= 0)
    {
        this->noise_rng_ = common::SeedableGaussian(static_cast<uint32_t>(seed));
    }

    RCLCPP_INFO(this->get_logger(),
        "Loaded current_pose noise config: mode=%s, stddev=(%.3f, %.3f, %.4f), seed=%ld",
        this->noise_mode_.c_str(), this->noise_stddev_x_, this->noise_stddev_y_,
        this->noise_stddev_yaw_, seed);
}

void CurrentPosePubNode::SimToMapTransform()
{
    // world<-map 变换统一经 TrackProvider 获取（start_pose 优先级见 common/README.md）。
    common::TrackProvider track_provider;
    const auto [ok, error] = track_provider.Load();
    if (!ok)
    {
        RCLCPP_ERROR(this->get_logger(),
            "Failed to load track data (%s), fallback to identity start transform.", error.c_str());
        this->T_start_.setIdentity();
        return;
    }

    const common::Transform t = track_provider.GetTransform(common::Frame::Map, common::Frame::World);
    this->T_start_ = tf2::Transform(
        tf2::Quaternion(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w),
        tf2::Vector3(t.translation.x, t.translation.y, t.translation.z));
}

} // namespace hps
