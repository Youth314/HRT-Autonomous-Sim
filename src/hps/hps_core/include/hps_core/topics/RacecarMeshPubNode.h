#pragma once

#include <mutex>
#include <memory>
#include <string>
#include <yaml-cpp/yaml.h>

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <foxglove_msgs/msg/scene_update.hpp>

#include "hps_core/common/ManagedNode.hpp"
#include "hps_core/common/TrackProvider.hpp"

namespace hps
{

// 发布 Foxglove 3D 场景 mesh：赛车（底盘 + 四轮）与赛道锥桶。
//
// 车模锚定为 /sim/odom（Gazebo 真值，world 系）。odom 发布的正是车模型原点位姿，
// 因此底盘 mesh 原点即落在 odom 位姿上；四轮按 racecar.sdf.xacro 的部件偏移
// （core_plugin 几何参数 + roll 90° 轮轴对齐）复现，保证车模与 odom 的相对位置
// 与 Gazebo 渲染一致。
//
// 锥桶位姿来自 TrackProvider（world 系），与车模同一坐标系，静态场景。
//
// 输出话题 /core/racecar_mesh（foxglove_msgs/msg/SceneUpdate），
// 车模随每个 odom 消息更新，锥桶由 1 Hz 定时器兜底重发（后连接的 Foxglove 客户端可见）。
class RacecarMeshPubNode : public common::ManagedNode
{
public:
    RacecarMeshPubNode();
    ~RacecarMeshPubNode() override = default;

private:
    void OnOdom(const nav_msgs::msg::Odometry::SharedPtr msg);
    void OnFallbackTimer();

    bool LoadTrackAndGeometry();
    bool LoadRacecarGeometry(const YAML::Node& root);

    // 构造车模实体：5 个 ModelPrimitive（底盘 + 四轮），锚定在 odom 位姿上。
    foxglove_msgs::msg::SceneEntity BuildCarEntity(const nav_msgs::msg::Odometry& odom) const;
    // 构造锥桶实体：每个赛道锥桶一个 ModelPrimitive。
    foxglove_msgs::msg::SceneEntity BuildConeEntity() const;
    static foxglove_msgs::msg::ModelPrimitive MakeModel(
        const geometry_msgs::msg::Pose& pose, const std::string& url);
    static std::string ConeModelUrl(const common::ConeRecord& cone);

    rclcpp::Publisher<foxglove_msgs::msg::SceneUpdate>::SharedPtr scene_pub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::TimerBase::SharedPtr fallback_timer_;

    std::string frame_id_;

    common::TrackProvider track_provider_;

    // racecar 几何参数（racecar.yaml core_plugin），缺省值与当前配置一致，
    // 加载失败时回退，保证车轮仍能正确摆放。
    double front_axle_x_ = 0.819;
    double rear_axle_x_ = 0.711;
    double half_track_ = 0.7;
};

} // namespace hps
