#include "hps_core/topics/RacecarMeshPubNode.h"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <yaml-cpp/yaml.h>

#include <chrono>
#include <cmath>

namespace hps
{
namespace
{

constexpr double kHalfPi = 1.57079632679489661923;

constexpr const char* kMeshPrefix = "package://hps_description/models/";

// 在 base 位姿上叠加 offset（offset 为相对 base 系的部件偏移）。
// 结果：p_world = R_base * t_offset + t_base；q_world = q_base * q_offset。
geometry_msgs::msg::Pose ComposePose(const geometry_msgs::msg::Pose& base,
                                     const common::Pose& offset)
{
    const common::Quaternion base_q{
        base.orientation.x, base.orientation.y, base.orientation.z, base.orientation.w};
    const common::Vec3 offset_world = common::QuatRotate(
        base_q, {offset.position.x, offset.position.y, offset.position.z});
    const common::Quaternion rot_world = common::QuatMultiply(base_q, offset.orientation);

    geometry_msgs::msg::Pose out;
    out.position.x = base.position.x + offset_world.x;
    out.position.y = base.position.y + offset_world.y;
    out.position.z = base.position.z + offset_world.z;
    out.orientation.x = rot_world.x;
    out.orientation.y = rot_world.y;
    out.orientation.z = rot_world.z;
    out.orientation.w = rot_world.w;
    return out;
}

// 锥桶颜色：取 DAE diffuse 值（与 Gazebo 渲染一致），Unknown 沿用黄色兜底。
foxglove_msgs::msg::Color ConeColorOf(common::ConeColor color)
{
    foxglove_msgs::msg::Color out;
    out.a = 1.0;
    switch (color)
    {
        case common::ConeColor::Red:
            out.r = 0.64; out.g = 0.20; out.b = 0.05;
            break;
        case common::ConeColor::Blue:
            out.r = 0.064; out.g = 0.186; out.b = 0.64;
            break;
        case common::ConeColor::Yellow:
        default:
            out.r = 0.85; out.g = 0.75; out.b = 0.05;
            break;
    }
    return out;
}

} // namespace

RacecarMeshPubNode::RacecarMeshPubNode() : common::ManagedNode("racecar_mesh_pub_node")
{
    RCLCPP_DEBUG(this->get_logger(), "RacecarMeshPubNode has been started.");

    this->declare_parameter<std::string>("mesh_topic", "/core/racecar_mesh");
    this->declare_parameter<std::string>("frame_id", "world");
    frame_id_ = this->get_parameter("frame_id").as_string();

    scene_pub_ = this->create_publisher<foxglove_msgs::msg::SceneUpdate>(
        this->get_parameter("mesh_topic").as_string(), 10);

    if (!LoadTrackAndGeometry())
    {
        // 赛道/几何加载失败不中止：车模渲染不依赖赛道，仅锥桶为空。
        RCLCPP_ERROR(this->get_logger(),
            "Track/geometry loading failed; cone meshes will be empty, car mesh still published.");
    }

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/sim/odom", 10, std::bind(&RacecarMeshPubNode::OnOdom, this, std::placeholders::_1));

    // 兜底重发：后连接的 Foxglove 客户端能在 1 s 内看到锥桶。
    fallback_timer_ = this->create_wall_timer(
        std::chrono::seconds(1), std::bind(&RacecarMeshPubNode::OnFallbackTimer, this));

    RCLCPP_INFO(this->get_logger(), "Publishing racecar/cone meshes on %s (frame %s).",
        this->get_parameter("mesh_topic").as_string().c_str(), frame_id_.c_str());
}

bool RacecarMeshPubNode::LoadTrackAndGeometry()
{
    const auto [ok, error] = track_provider_.Load();
    if (!ok)
    {
        RCLCPP_ERROR(this->get_logger(), "TrackProvider load failed: %s", error.c_str());
    }

    std::string package_share;
    try
    {
        package_share = ament_index_cpp::get_package_share_directory("hps_description");
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to resolve hps_description share: %s", e.what());
        return false;
    }

    return ok && LoadRacecarGeometry(package_share + "/config/racecar.yaml");
}

bool RacecarMeshPubNode::LoadRacecarGeometry(const std::string& config_path)
{
    try
    {
        const YAML::Node root = YAML::LoadFile(config_path);
        const YAML::Node core = root["core_plugin"];
        if (!core)
        {
            RCLCPP_ERROR(this->get_logger(), "%s missing core_plugin section.", config_path.c_str());
            return false;
        }
        front_axle_x_ = core["cog_to_front_axle"].as<double>();
        rear_axle_x_ = core["cog_to_rear_axle"].as<double>();
        half_track_ = 0.5 * core["track_width"].as<double>();
        RCLCPP_INFO(this->get_logger(),
            "Loaded racecar geometry: front_axle=%.3f rear_axle=%.3f half_track=%.3f",
            front_axle_x_, rear_axle_x_, half_track_);
        return true;
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to load racecar geometry %s: %s",
            config_path.c_str(), e.what());
        return false;
    }
}

void RacecarMeshPubNode::OnOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    foxglove_msgs::msg::SceneUpdate update;
    update.entities.push_back(BuildCarEntity(*msg));
    scene_pub_->publish(update);
}

void RacecarMeshPubNode::OnFallbackTimer()
{
    foxglove_msgs::msg::SceneUpdate update;
    update.entities.push_back(BuildConeEntity());
    scene_pub_->publish(update);
}

foxglove_msgs::msg::SceneEntity RacecarMeshPubNode::BuildCarEntity(
    const nav_msgs::msg::Odometry& odom) const
{
    foxglove_msgs::msg::SceneEntity entity;
    entity.timestamp = odom.header.stamp;
    entity.frame_id = frame_id_;
    entity.id = "hps_racecar";
    entity.lifetime.sec = 0;
    entity.lifetime.nanosec = 0;
    entity.frame_locked = true;

    const geometry_msgs::msg::Pose& base = odom.pose.pose;

    // 底盘：mesh 原点即 chassis link 原点 = 模型原点，与 odom 位姿恒等。
    entity.models.push_back(MakeModel(base, kMeshPrefix + std::string("racecar/meshes/chassis.dae")));

    // 四轮：SDF 部件偏移（相对 chassis，x 前 y 左 z 上），roll 90° 使轮轴对齐 Y 向。
    // wheel_center_z 恒为 0（racecar.sdf.xacro 历史配置）。
    const common::Quaternion wheel_rot = common::QuatFromRPY(kHalfPi, 0.0, 0.0);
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
        entity.models.push_back(MakeModel(
            ComposePose(base, offset), kMeshPrefix + std::string("racecar/meshes/") + wheel.mesh));
    }

    return entity;
}

foxglove_msgs::msg::SceneEntity RacecarMeshPubNode::BuildConeEntity() const
{
    foxglove_msgs::msg::SceneEntity entity;
    entity.timestamp = this->now();
    entity.frame_id = frame_id_;
    entity.id = "hps_cones";
    entity.lifetime.sec = 0;
    entity.lifetime.nanosec = 0;
    entity.frame_locked = true;

    for (const auto& cone : track_provider_.GetCones(common::Frame::World))
    {
        geometry_msgs::msg::Pose pose;
        pose.position.x = cone.pose.position.x;
        pose.position.y = cone.pose.position.y;
        pose.position.z = cone.pose.position.z;
        pose.orientation.x = cone.pose.orientation.x;
        pose.orientation.y = cone.pose.orientation.y;
        pose.orientation.z = cone.pose.orientation.z;
        pose.orientation.w = cone.pose.orientation.w;
        foxglove_msgs::msg::ModelPrimitive model = MakeModel(pose, ConeModelUrl(cone));
        // 显式上色：避免 Foxglove 不解析 DAE 内嵌材质时锥桶显示为灰色。
        // 颜色取 DAE diffuse 值，与 Gazebo 渲染一致。
        model.override_color = true;
        model.color = ConeColorOf(cone.color);
        entity.models.push_back(model);
    }

    return entity;
}

foxglove_msgs::msg::ModelPrimitive RacecarMeshPubNode::MakeModel(
    const geometry_msgs::msg::Pose& pose, const std::string& url)
{
    foxglove_msgs::msg::ModelPrimitive model;
    model.pose = pose;
    model.scale.x = 1.0;
    model.scale.y = 1.0;
    model.scale.z = 1.0;
    model.color.r = 1.0;
    model.color.g = 1.0;
    model.color.b = 1.0;
    model.color.a = 1.0;
    model.override_color = false;
    model.url = url;
    return model;
}

std::string RacecarMeshPubNode::ConeModelUrl(const common::ConeRecord& cone)
{
    const bool big = cone.size.z >= 0.7;
    switch (cone.color)
    {
        case common::ConeColor::Red:
            return kMeshPrefix + std::string("cones/small_red_cone/meshes/small_red_cone.dae");
        case common::ConeColor::Blue:
            return kMeshPrefix + std::string("cones/small_blue_cone/meshes/small_blue_cone.dae");
        case common::ConeColor::Yellow:
            return big ? kMeshPrefix + std::string("cones/big_yellow_cone/meshes/big_yellow_cone.dae")
                       : kMeshPrefix + std::string("cones/small_yellow_cone/meshes/small_yellow_cone.dae");
        default: // ConeColor::Unknown
            return kMeshPrefix + std::string("cones/small_yellow_cone/meshes/small_yellow_cone.dae");
    }
}

} // namespace hps
