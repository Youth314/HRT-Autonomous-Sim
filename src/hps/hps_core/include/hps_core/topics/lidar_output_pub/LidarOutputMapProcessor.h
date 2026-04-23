#pragma once

#include <string>
#include <unordered_set>
#include <vector>

#include "hps_core/common/MapTypes.hpp"

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>

namespace hps
{
namespace lidar_output_pub
{

// 负责 lidar_output 的地图侧处理流程：
// 1) 接收整图数据
// 2) 接收/加载配置
// 3) 做可见范围裁减
// 4) 对裁减结果做噪声处理（当前留空）
// 5) 按增量建图策略输出总修改操作（UpdateOp）
class LidarOutputMapProcessor
{
public:
    struct Config
    {
        struct LidarMount
        {
            double x = 0.0;
            double y = 0.0;
            double z = 0.0;
            double yaw = 0.0;
        };

        LidarMount mount;
        double range_min = 0.0;
        double range_max = 40.0;
        double fov_deg = 120.0;

        // 噪声模式占位：当前仅保留接口，不做实际噪声化。
        std::string noise_mode = "none";
    };

    // 接口1：主节点传入整图数据（约定输入为 world 坐标系）。
    void SetMapData(const std::vector<common::ConeRecord>& map_data_world);

    // 接口2：主节点传入配置（来自 lidar_output_pub.yaml 的解析结果）。
    void SetConfig(const Config& config);

    // 核心处理：基于当前位姿做可见裁减 + 噪声占位 + 生成总修改操作。
    // 输入：
    // - t_world_map: world->map
    // - t_world_vehicle: world->vehicle
    // 输出：
    // - 内部缓存 generated_ops_
    void ProcessFrame(const tf2::Transform& t_world_map, const tf2::Transform& t_world_vehicle);

    // 接口3：供主节点获取“本帧总修改操作”，读取后清空缓存。
    std::vector<common::UpdateOp> TakeGeneratedOps();

    // 重置增量建图状态：清空已入图目标，后续再次可见时重新输出 Upsert。
    void ResetIncrementalMap();

private:
    struct VisibleCone
    {
        common::ConeRecord cone_in_map;
    };

    bool IsVisibleInLidar(const tf2::Vector3& p_map, const tf2::Transform& t_lidar_map) const;
    void ApplyNoiseInPlace(std::vector<VisibleCone>& visible_cones);

    std::vector<common::ConeRecord> map_data_world_;
    Config config_;
    bool has_config_ = false;

    double range_min_sq_ = 0.0;
    double range_max_sq_ = 40.0 * 40.0;
    double tan_half_fov_ = 0.0;

    // 已经进入 /lidar_output 增量地图的目标 id。
    std::unordered_set<uint32_t> mapped_ids_;
    std::vector<common::UpdateOp> generated_ops_;
};

} // namespace lidar_output_pub
} // namespace hps
