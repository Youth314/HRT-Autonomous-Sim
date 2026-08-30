#pragma once

#include <cmath>
#include <cstdint>
#include <string>

namespace has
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

// —— 四元数与刚体变换运算（零依赖实现，供坐标系换算使用）——

inline Quaternion QuatMultiply(const Quaternion& a, const Quaternion& b)
{
    Quaternion out;
    out.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
    out.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
    out.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
    out.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
    return out;
}

inline Quaternion QuatConjugate(const Quaternion& q)
{
    return {-q.x, -q.y, -q.z, q.w};
}

// 向量经四元数旋转：v' = q * (v, 0) * q^-1
inline Vec3 QuatRotate(const Quaternion& q, const Vec3& v)
{
    const Quaternion p{v.x, v.y, v.z, 0.0};
    const Quaternion r = QuatMultiply(QuatMultiply(q, p), QuatConjugate(q));
    return {r.x, r.y, r.z};
}

// RPY -> 四元数（ZYX 顺序）。
inline Quaternion QuatFromRPY(double roll, double pitch, double yaw)
{
    const double cr = std::cos(roll * 0.5);
    const double sr = std::sin(roll * 0.5);
    const double cp = std::cos(pitch * 0.5);
    const double sp = std::sin(pitch * 0.5);
    const double cy = std::cos(yaw * 0.5);
    const double sy = std::sin(yaw * 0.5);

    Quaternion q;
    q.w = cr * cp * cy + sr * sp * sy;
    q.x = sr * cp * cy - cr * sp * sy;
    q.y = cr * sp * cy + sr * cp * sy;
    q.z = cr * cp * sy - sr * sp * cy;
    return q;
}

// 四元数 -> RPY（ZYX 顺序），QuatFromRPY 的逆运算。
inline void RPYFromQuat(const Quaternion& q, double& roll, double& pitch, double& yaw)
{
    const double sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z);
    const double cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
    roll = std::atan2(sinr_cosp, cosr_cosp);

    const double sinp = 2.0 * (q.w * q.y - q.z * q.x);
    pitch = (std::abs(sinp) >= 1.0) ? std::copysign(M_PI / 2.0, sinp) : std::asin(sinp);

    const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    yaw = std::atan2(siny_cosp, cosy_cosp);
}

// 刚体变换（旋转 + 平移）。语义：p_目标系 = rotation * p_源系 + translation。
struct Transform
{
    Quaternion rotation;
    Vec3 translation;
};

// 复合变换：先应用 b，再应用 a（即 a ∘ b）。
inline Transform Compose(const Transform& a, const Transform& b)
{
    Transform out;
    out.rotation = QuatMultiply(a.rotation, b.rotation);
    const Vec3 rotated = QuatRotate(a.rotation, b.translation);
    out.translation = {a.translation.x + rotated.x,
                       a.translation.y + rotated.y,
                       a.translation.z + rotated.z};
    return out;
}

inline Transform Inverse(const Transform& t)
{
    Transform out;
    out.rotation = QuatConjugate(t.rotation);
    const Vec3 rotated = QuatRotate(out.rotation, t.translation);
    out.translation = {-rotated.x, -rotated.y, -rotated.z};
    return out;
}

inline Vec3 Apply(const Transform& t, const Vec3& p)
{
    const Vec3 rotated = QuatRotate(t.rotation, p);
    return {rotated.x + t.translation.x,
            rotated.y + t.translation.y,
            rotated.z + t.translation.z};
}

inline Pose Apply(const Transform& t, const Pose& pose)
{
    Pose out;
    out.position = Apply(t, pose.position);
    out.orientation = QuatMultiply(t.rotation, pose.orientation);
    return out;
}

// 位姿与变换互转：位姿即"该坐标系原点在参考系下的变换"。
inline Transform TransformFromPose(const Pose& pose)
{
    return {pose.orientation, pose.position};
}

inline Pose PoseFromTransform(const Transform& t)
{
    Pose out;
    out.position = t.translation;
    out.orientation = t.rotation;
    return out;
}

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
} // namespace has
