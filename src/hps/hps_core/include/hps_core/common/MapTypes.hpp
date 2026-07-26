#pragma once

#include <cstdint>
#include <string>

namespace hps
{
namespace common
{

// 锥桶颜色。枚举值即对外消息 label 字段的数值约定
// （red=0, blue=1, yellow=2, unknown=100），经 LabelOf() 转换输出。
enum class ConeColor : uint8_t
{
    Red = 0,
    Blue = 1,
    Yellow = 2,
    Unknown = 100
};

// 颜色 -> 对外 label 数值。
// /sense_cone_bbox 可直接基于该值映射到 Detection3D.results[*].hypothesis.class_id。
inline int LabelOf(ConeColor color)
{
    return static_cast<int>(color);
}

// POD 几何类型：字段布局镜像 geometry_msgs，便于按分量互转。
// 与 ROS 消息类型的整体转换见 MapTypesRos.hpp（仅 ROS 节点侧 include，
// 本文件保持零 ROS 依赖，供 Gazebo 插件等非 ROS 代码复用）。
struct Vec3
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

struct Quaternion
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double w = 1.0;
};

struct Pose
{
    Vec3 position;
    Quaternion orientation;
};

// 全局地图中的单个桩桶记录。
struct ConeRecord
{
    uint32_t id = 0;
    std::string name;                     // track.json 的 name 字段（蓝图主键，与 world 实体名一致）
    ConeColor color = ConeColor::Unknown; // 颜色（对外 label 值经 LabelOf 转换）
    Pose pose;
    Vec3 size;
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
