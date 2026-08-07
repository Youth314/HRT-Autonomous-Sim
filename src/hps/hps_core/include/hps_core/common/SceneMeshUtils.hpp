#pragma once

#include <string>

#include <foxglove_msgs/msg/color.hpp>
#include <foxglove_msgs/msg/model_primitive.hpp>
#include <geometry_msgs/msg/pose.hpp>

#include "hps_core/common/MapTypes.hpp"

namespace hps
{
namespace scene_mesh_utils
{

constexpr double kHalfPi = 1.57079632679489661923;

constexpr const char* kMeshPrefix = "package://hps_description/models/";

// 在 base 位姿上叠加 offset（offset 为相对 base 系的部件偏移）。
// 结果：p_world = R_base * t_offset + t_base；q_world = q_base * q_offset。
inline geometry_msgs::msg::Pose ComposePose(const geometry_msgs::msg::Pose& base,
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

// 单个模型图元：pose + mesh URL（不覆盖颜色，模型自带材质）。
inline foxglove_msgs::msg::ModelPrimitive MakeModel(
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

// 锥桶颜色：取 DAE diffuse 值（与 Gazebo 渲染一致），Unknown 沿用黄色兜底。
inline foxglove_msgs::msg::Color ConeColorOf(common::ConeColor color)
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

// 锥桶模型 URL：按颜色/高度（≥0.7 为大锥桶）选择 DAE 资源。
inline std::string ConeModelUrl(const common::ConeRecord& cone)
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

} // namespace scene_mesh_utils
} // namespace hps
