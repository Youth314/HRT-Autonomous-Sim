#pragma once

#include <cstdint>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/vector3.hpp>

namespace hps
{
namespace common
{

// 全局地图中的单个桩桶记录。
struct ConeRecord
{
    uint32_t id = 0;
    // 通用颜色标签约定：red=0, blue=1, yellow=2, unknown=100。
    // /sense_cone_bbox 可直接基于该值映射到 Detection3D.results[*].hypothesis.class_id。
    int label = 100;
    geometry_msgs::msg::Pose pose;
    geometry_msgs::msg::Vector3 size;
};

enum class UpdateType : uint8_t
{
    Upsert = 0,
    Erase = 1,
    ResetAll = 2
};

// 增量修改请求。
struct UpdateOp
{
    UpdateType type = UpdateType::Upsert;
    ConeRecord cone;
    uint32_t id = 0;
};

} // namespace common
} // namespace hps
