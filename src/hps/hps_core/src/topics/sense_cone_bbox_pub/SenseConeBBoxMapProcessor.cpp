#include "hps_core/topics/sense_cone_bbox_pub/SenseConeBBoxMapProcessor.h"

#include <cmath>
#include <unordered_set>
#include <utility>

#include <tf2/LinearMath/Quaternion.h>

namespace hps
{
namespace sense_cone_bbox_pub
{

void SenseConeBBoxMapProcessor::SetMapData(const std::vector<common::ConeRecord>& map_data_world)
{
    map_data_world_ = map_data_world;
}

void SenseConeBBoxMapProcessor::SetConfig(const Config& config)
{
    config_ = config;
    has_config_ = true;

    range_min_sq_ = config_.range_min * config_.range_min;
    range_max_sq_ = config_.range_max * config_.range_max;
    tan_half_fov_ = std::tan(config_.fov_deg * 0.5 * M_PI / 180.0);

    // 位置噪声按配置固定播种（seed < 0 时保持随机播种）
    if (config_.position_noise.seed >= 0)
    {
        noise_rng_ = common::SeedableGaussian(static_cast<uint32_t>(config_.position_noise.seed));
    }
}

bool SenseConeBBoxMapProcessor::IsVisibleInLidar(
    const tf2::Vector3& p_map, const tf2::Transform& t_lidar_map) const
{
    const tf2::Vector3 p_lidar = t_lidar_map * p_map;
    const double x = p_lidar.x();
    const double y = p_lidar.y();
    const double z = p_lidar.z();
    const double range_sq = x * x + y * y + z * z;

    if (range_sq < range_min_sq_ || range_sq > range_max_sq_)
    {
        return false;
    }
    if (x <= 0.0)
    {
        return false;
    }

    return std::abs(y) <= x * tan_half_fov_;
}

void SenseConeBBoxMapProcessor::ApplyNoiseInPlace(std::vector<VisibleDetection>& visible_detections)
{
    // 每帧白噪声：normal 模式下对 lidar 系检测位置逐帧采样（stddev=0 的分量无影响）
    if (config_.position_noise.mode != "normal")
    {
        return;
    }

    for (auto& visible : visible_detections)
    {
        auto& position = visible.detection.cone.pose.position;
        position.x += noise_rng_.Sample(config_.position_noise.stddev_x);
        position.y += noise_rng_.Sample(config_.position_noise.stddev_y);
        position.z += noise_rng_.Sample(config_.position_noise.stddev_z);
    }
}

void SenseConeBBoxMapProcessor::ProcessFrame(
    const tf2::Transform& t_world_map, const tf2::Transform& t_world_vehicle)
{
    generated_ops_.clear();
    if (!has_config_)
    {
        return;
    }

    const tf2::Transform t_map_world = t_world_map.inverse();
    const tf2::Transform t_map_vehicle = t_map_world * t_world_vehicle;

    tf2::Quaternion q_vehicle_lidar;
    q_vehicle_lidar.setRPY(0.0, 0.0, config_.mount.yaw);
    const tf2::Transform t_vehicle_lidar(
        q_vehicle_lidar,
        tf2::Vector3(config_.mount.x, config_.mount.y, config_.mount.z));
    const tf2::Transform t_map_lidar = t_map_vehicle * t_vehicle_lidar;
    const tf2::Transform t_lidar_map = t_map_lidar.inverse();

    std::vector<VisibleDetection> visible_detections;
    visible_detections.reserve(map_data_world_.size());
    std::unordered_set<uint32_t> current_visible_ids;

    for (const auto& cone_world : map_data_world_)
    {
        const tf2::Vector3 p_world(
            cone_world.pose.position.x,
            cone_world.pose.position.y,
            cone_world.pose.position.z);
        const tf2::Vector3 p_map = t_map_world * p_world;

        if (!IsVisibleInLidar(p_map, t_lidar_map))
        {
            continue;
        }

        const tf2::Vector3 p_lidar = t_lidar_map * p_map;

        const tf2::Quaternion q_world(
            cone_world.pose.orientation.x,
            cone_world.pose.orientation.y,
            cone_world.pose.orientation.z,
            cone_world.pose.orientation.w);
        const tf2::Quaternion q_map = t_map_world.getRotation() * q_world;
        const tf2::Quaternion q_lidar = t_lidar_map.getRotation() * q_map;

        DetectionRecord detection;
        detection.cone = cone_world;
        detection.detection.score = 1.0;
        detection.cone.pose.position.x = p_lidar.x();
        detection.cone.pose.position.y = p_lidar.y();
        detection.cone.pose.position.z = p_lidar.z();
        detection.cone.pose.orientation.x = q_lidar.x();
        detection.cone.pose.orientation.y = q_lidar.y();
        detection.cone.pose.orientation.z = q_lidar.z();
        detection.cone.pose.orientation.w = q_lidar.w();
        // /sense_cone_bbox 的 bbox 尺寸固定，由独立配置文件驱动，不直接复用 track 中的 size。
        detection.cone.size.x = config_.bbox_size.x;
        detection.cone.size.y = config_.bbox_size.y;
        detection.cone.size.z = config_.bbox_size.z;

        visible_detections.push_back(VisibleDetection{detection});
        current_visible_ids.insert(detection.cone.id);
    }

    // 第二部分：对可见裁减结果做噪声处理（当前占位）。
    ApplyNoiseInPlace(visible_detections);

    // 第三部分：汇总“总修改操作”。
    // 1) 当前可见检测输出 upsert。
    for (const auto& visible : visible_detections)
    {
        UpdateOp op;
        op.type = UpdateType::Upsert;
        op.id = visible.detection.cone.id;
        op.detection = visible.detection;
        generated_ops_.push_back(op);
    }

    // 2) 上一帧可见、当前不可见的检测输出 erase。
    for (const uint32_t old_id : last_visible_ids_)
    {
        if (current_visible_ids.find(old_id) != current_visible_ids.end())
        {
            continue;
        }

        UpdateOp op;
        op.type = UpdateType::Erase;
        op.id = old_id;
        generated_ops_.push_back(op);
    }

    last_visible_ids_ = std::move(current_visible_ids);
}

std::vector<UpdateOp> SenseConeBBoxMapProcessor::TakeGeneratedOps()
{
    std::vector<UpdateOp> out = std::move(generated_ops_);
    generated_ops_.clear();
    return out;
}

void SenseConeBBoxMapProcessor::Reset()
{
    last_visible_ids_.clear();
    generated_ops_.clear();
}

} // namespace sense_cone_bbox_pub
} // namespace hps
