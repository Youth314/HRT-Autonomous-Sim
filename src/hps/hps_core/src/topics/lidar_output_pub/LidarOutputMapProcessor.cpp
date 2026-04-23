#include "hps_core/topics/lidar_output_pub/LidarOutputMapProcessor.h"

#include <cmath>

namespace hps
{
namespace lidar_output_pub
{

void LidarOutputMapProcessor::SetMapData(const std::vector<common::ConeRecord>& map_data_world)
{
    map_data_world_ = map_data_world;
}

void LidarOutputMapProcessor::SetConfig(const Config& config)
{
    config_ = config;
    has_config_ = true;

    range_min_sq_ = config_.range_min * config_.range_min;
    range_max_sq_ = config_.range_max * config_.range_max;
    tan_half_fov_ = std::tan(config_.fov_deg * 0.5 * M_PI / 180.0);
}

bool LidarOutputMapProcessor::IsVisibleInLidar(const tf2::Vector3& p_map, const tf2::Transform& t_lidar_map) const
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

void LidarOutputMapProcessor::ApplyNoiseInPlace(std::vector<VisibleCone>& visible_cones)
{
    // 第二阶段占位：
    // 当前按需求先不做噪声化处理，保留接口供后续按 noise_mode 扩展。
    (void)visible_cones;
}

void LidarOutputMapProcessor::ProcessFrame(const tf2::Transform& t_world_map, const tf2::Transform& t_world_vehicle)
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

    std::vector<VisibleCone> visible_cones;
    visible_cones.reserve(map_data_world_.size());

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

        common::ConeRecord cone_map = cone_world;
        cone_map.pose.position.x = p_map.x();
        cone_map.pose.position.y = p_map.y();
        cone_map.pose.position.z = p_map.z();

        const tf2::Quaternion q_world(
            cone_world.pose.orientation.x,
            cone_world.pose.orientation.y,
            cone_world.pose.orientation.z,
            cone_world.pose.orientation.w);
        const tf2::Quaternion q_map = t_map_world.getRotation() * q_world;
        cone_map.pose.orientation.x = q_map.x();
        cone_map.pose.orientation.y = q_map.y();
        cone_map.pose.orientation.z = q_map.z();
        cone_map.pose.orientation.w = q_map.w();

        visible_cones.push_back(VisibleCone{cone_map});
    }

    // 第二部分：对可见裁减结果做噪声处理（当前占位）。
    ApplyNoiseInPlace(visible_cones);

    // 第三部分：汇总“总修改操作”。
    // 增量建图策略：首次看到就入图，后续重复看到不再更新。
    for (const auto& visible : visible_cones)
    {
        if (!mapped_ids_.insert(visible.cone_in_map.id).second)
        {
            continue;
        }

        common::UpdateOp op;
        op.type = common::UpdateType::Upsert;
        op.id = visible.cone_in_map.id;
        op.cone = visible.cone_in_map;
        generated_ops_.push_back(op);
    }
}

std::vector<common::UpdateOp> LidarOutputMapProcessor::TakeGeneratedOps()
{
    std::vector<common::UpdateOp> out = std::move(generated_ops_);
    generated_ops_.clear();
    return out;
}

void LidarOutputMapProcessor::ResetIncrementalMap()
{
    mapped_ids_.clear();
    generated_ops_.clear();
}

} // namespace lidar_output_pub
} // namespace hps
