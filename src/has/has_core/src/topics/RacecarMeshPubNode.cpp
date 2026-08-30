#include "has_core/topics/RacecarMeshPubNode.h"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <functional>

#include "has_core/common/SceneMeshUtils.hpp"

namespace has
{

RacecarMeshPubNode::RacecarMeshPubNode() : common::ManagedNode("racecar_mesh_pub_node")
{
    RCLCPP_DEBUG(this->get_logger(), "RacecarMeshPubNode has been started.");

    this->declare_parameter<std::string>("mesh_topic", mesh_topic_);
    this->declare_parameter<std::string>("frame_id", frame_id_);
    this->declare_parameter<int>("publish_rate", publish_rate_hz_);
    mesh_topic_ = this->get_parameter("mesh_topic").as_string();
    frame_id_ = this->get_parameter("frame_id").as_string();
    publish_rate_hz_ = this->get_parameter("publish_rate").as_int();

    scene_pub_ = this->create_publisher<foxglove_msgs::msg::SceneUpdate>(mesh_topic_, 10);

    auto config_opt = LoadPackageYaml("has_description", "racecar.yaml");
    if (!config_opt || !LoadRacecarGeometry(*config_opt))
    {
        // 几何加载失败不中止：车轮按缺省几何摆放，车模仍正常发布。
        RCLCPP_ERROR(this->get_logger(),
            "Racecar geometry loading failed; wheels fall back to default geometry.");
    }

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/sim/odom", 10, std::bind(&RacecarMeshPubNode::OnOdom, this, std::placeholders::_1));

    const double period_s = 1.0 / static_cast<double>(std::max(publish_rate_hz_, 1));
    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(period_s));
    publish_timer_ = rclcpp::create_timer(
        this->get_node_base_interface(), this->get_node_timers_interface(),
        this->get_clock(), rclcpp::Duration(period),
        std::bind(&RacecarMeshPubNode::OnPublishTimer, this));

    RCLCPP_INFO(this->get_logger(), "Publishing racecar mesh on %s (frame %s, %d Hz).",
        mesh_topic_.c_str(), frame_id_.c_str(), publish_rate_hz_);
}

bool RacecarMeshPubNode::LoadRacecarGeometry(const YAML::Node& root)
{
    // 车辆局部几何唯一真源：racecar.yaml 的 geometry 段（CG 为原点），
    // 与 xacro / RacecarCorePlugin（经 SDF）同源。
    const YAML::Node geometry = root["geometry"];
    if (!geometry)
    {
        RCLCPP_ERROR(this->get_logger(), "racecar.yaml missing geometry section.");
        return false;
    }
    try
    {
        front_axle_x_ = geometry["cog_to_front_axle"].as<double>();
        rear_axle_x_ = geometry["cog_to_rear_axle"].as<double>();
        half_track_ = 0.5 * geometry["track_width"].as<double>();
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to parse racecar geometry: %s", e.what());
        return false;
    }
    RCLCPP_INFO(this->get_logger(),
        "Loaded racecar geometry: front_axle=%.3f rear_axle=%.3f half_track=%.3f",
        front_axle_x_, rear_axle_x_, half_track_);
    return true;
}

void RacecarMeshPubNode::OnOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(odom_mutex_);
    latest_odom_ = *msg;
    has_odom_ = true;
}

void RacecarMeshPubNode::OnPublishTimer()
{
    // use_sim_time 下节点时钟即 sim 时间：/clock 未就绪时 now()==0，跳过避免发零戳消息。
    if (this->now().nanoseconds() <= 0)
    {
        return;
    }

    nav_msgs::msg::Odometry odom;
    {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        if (!has_odom_)
        {
            return;
        }
        odom = latest_odom_;
    }

    foxglove_msgs::msg::SceneUpdate update;
    update.entities.push_back(BuildCarEntity(odom));
    scene_pub_->publish(update);
}

foxglove_msgs::msg::SceneEntity RacecarMeshPubNode::BuildCarEntity(
    const nav_msgs::msg::Odometry& odom) const
{
    foxglove_msgs::msg::SceneEntity entity;
    entity.timestamp = odom.header.stamp;
    entity.frame_id = frame_id_;
    entity.id = "has_racecar";
    entity.lifetime.sec = 0;
    entity.lifetime.nanosec = 0;
    entity.frame_locked = true;

    const geometry_msgs::msg::Pose& base = odom.pose.pose;

    // 底盘：mesh 原点即 chassis link 原点 = 模型原点，与 odom 位姿恒等。
    entity.models.push_back(scene_mesh_utils::MakeModel(
        base, scene_mesh_utils::kMeshPrefix + std::string("racecar/meshes/chassis.dae")));

    // 四轮：SDF 部件偏移（相对 chassis，x 前 y 左 z 上），roll 90° 使轮轴对齐 Y 向。
    // wheel_center_z 恒为 0（racecar.sdf.xacro 历史配置）。
    const common::Quaternion wheel_rot = common::QuatFromRPY(scene_mesh_utils::kHalfPi, 0.0, 0.0);
    const struct
    {
        double x;
        double y;
        const char* mesh;
    } wheels[] = {
        { front_axle_x_,  half_track_, "wheel_left.dae" },   // lf
        { front_axle_x_, -half_track_, "wheel_right.dae" },  // rf
        { -rear_axle_x_,  half_track_, "wheel_left.dae" },   // lb
        { -rear_axle_x_, -half_track_, "wheel_right.dae" },  // rb
    };
    for (const auto& wheel : wheels)
    {
        const common::Pose offset{{wheel.x, wheel.y, 0.0}, wheel_rot};
        entity.models.push_back(scene_mesh_utils::MakeModel(
            scene_mesh_utils::ComposePose(base, offset),
            scene_mesh_utils::kMeshPrefix + std::string("racecar/meshes/") + wheel.mesh));
    }

    return entity;
}

} // namespace has
