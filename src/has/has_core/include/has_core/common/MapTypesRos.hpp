#pragma once

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/vector3.hpp>

#include "has_core/common/MapTypes.hpp"

namespace has
{
namespace common
{

// MapTypes 中 POD 几何类型与 ROS 消息类型的互转辅助。
// 仅 ROS 节点侧 include 本文件，MapTypes 本体保持零 ROS 依赖。

inline geometry_msgs::msg::Vector3 ToRosVector3(const Vec3& in)
{
    geometry_msgs::msg::Vector3 out;
    out.x = in.x;
    out.y = in.y;
    out.z = in.z;
    return out;
}

inline geometry_msgs::msg::Pose ToRosPose(const Pose& in)
{
    geometry_msgs::msg::Pose out;
    out.position.x = in.position.x;
    out.position.y = in.position.y;
    out.position.z = in.position.z;
    out.orientation.x = in.orientation.x;
    out.orientation.y = in.orientation.y;
    out.orientation.z = in.orientation.z;
    out.orientation.w = in.orientation.w;
    return out;
}

} // namespace common
} // namespace has
