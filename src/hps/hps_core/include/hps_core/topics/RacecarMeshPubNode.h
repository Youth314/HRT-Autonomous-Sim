#pragma once

#include <mutex>
#include <string>
#include <yaml-cpp/yaml.h>

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <foxglove_msgs/msg/scene_update.hpp>

#include "hps_core/common/ManagedNode.hpp"

namespace hps
{

// 发布 Foxglove 3D 场景 mesh：赛车（底盘 + 四轮）。赛道锥桶见 ConeMeshPubNode（/core/cone_mesh）。
//
// 车模锚定为 /sim/odom（Gazebo 真值，world 系）。odom 发布的正是车模型原点位姿，
// 因此底盘 mesh 原点即落在 odom 位姿上；四轮按 racecar.sdf.xacro 的部件偏移
// （core_plugin 几何参数 + roll 90° 轮轴对齐）复现，保证车模与 odom 的相对位置
// 与 Gazebo 渲染一致。
//
// 输出话题 /core/racecar_mesh（foxglove_msgs/msg/SceneUpdate）。odom 为 500 Hz，
// 本节点以 publish_rate（默认 100 Hz）定时器节流重发最新位姿，降低 Foxglove 渲染压力。
class RacecarMeshPubNode : public common::ManagedNode
{
public:
    RacecarMeshPubNode();
    ~RacecarMeshPubNode() override = default;

private:
    void OnOdom(const nav_msgs::msg::Odometry::SharedPtr msg);
    void OnPublishTimer();

    bool LoadRacecarGeometry(const YAML::Node& root);

    // 构造车模实体：5 个 ModelPrimitive（底盘 + 四轮），锚定在 odom 位姿上。
    foxglove_msgs::msg::SceneEntity BuildCarEntity(const nav_msgs::msg::Odometry& odom) const;

    rclcpp::Publisher<foxglove_msgs::msg::SceneUpdate>::SharedPtr scene_pub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::TimerBase::SharedPtr publish_timer_;

    std::mutex odom_mutex_;
    bool has_odom_ = false;
    nav_msgs::msg::Odometry latest_odom_;

    std::string mesh_topic_ = "/core/racecar_mesh"; // 发布话题名参数
    std::string frame_id_ = "world";
    int publish_rate_hz_ = 100;

    // racecar 几何参数（racecar.yaml core_plugin），缺省值与当前配置一致，
    // 加载失败时回退，保证车轮仍能正确摆放。
    double front_axle_x_ = 0.819;
    double rear_axle_x_ = 0.711;
    double half_track_ = 0.7;
};

} // namespace hps
