#pragma once

#include <string>
#include <unordered_set>
#include <vector>

#include "hps_core/common/MapTypes.hpp"
#include "hps_core/common/NoiseModel.hpp"
#include "hps_core/topics/sense_cone_bbox_pub/SenseConeBBoxTypes.hpp"

#include <tf2/LinearMath/Transform.h>

namespace hps
{
namespace sense_cone_bbox_pub
{

// 负责 sense_cone_bbox 的地图侧处理流程：
// 1) 接收整图数据
// 2) 接收配置
// 3) 做可见范围裁减
// 4) 对裁减结果做噪声处理（当前留空）
// 5) 按当前帧检测表语义输出总修改操作（UpdateOp）
class SenseConeBBoxMapProcessor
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

        struct BBoxSize
        {
            double x = 0.2;
            double y = 0.2;
            double z = 0.5;
        };

        BBoxSize bbox_size;

        // 位置噪声配置（lidar 系，每帧白噪声）
        struct PositionNoise
        {
            std::string mode = "none"; // none | normal
            double stddev_x = 0.0;
            double stddev_y = 0.0;
            double stddev_z = 0.0;
            int64_t seed = -1; // >=0 时固定播种（噪声序列可复现）
        };

        PositionNoise position_noise;
    };

    // 接口1：主节点传入整图数据（约定输入为 world 坐标系）。
    void SetMapData(const std::vector<common::ConeRecord>& map_data_world);

    // 接口2：主节点传入配置（来自 sense_cone_bbox_pub.yaml 的解析结果）。
    void SetConfig(const Config& config);

    // 核心处理：基于当前位姿做可见裁减 + 噪声占位 + 生成当前帧检测表操作。
    // 输入：
    // - t_world_map: world->map
    // - t_world_vehicle: world->vehicle
    // 输出：
    // - 内部缓存 generated_ops_
    void ProcessFrame(const tf2::Transform& t_world_map, const tf2::Transform& t_world_vehicle);

    // 接口3：供主节点获取“本帧总修改操作”，读取后清空缓存。
    std::vector<UpdateOp> TakeGeneratedOps();

    // 重置当前帧可见状态，供未来需要外部重置时使用。
    void Reset();

private:
    struct VisibleDetection
    {
        DetectionRecord detection;
    };

    bool IsVisibleInLidar(const tf2::Vector3& p_map, const tf2::Transform& t_lidar_map) const;
    void ApplyNoiseInPlace(std::vector<VisibleDetection>& visible_detections);

    std::vector<common::ConeRecord> map_data_world_;
    Config config_;
    bool has_config_ = false;

    double range_min_sq_ = 0.0;
    double range_max_sq_ = 40.0 * 40.0;
    double tan_half_fov_ = 0.0;

    std::unordered_set<uint32_t> last_visible_ids_;
    std::vector<UpdateOp> generated_ops_;

    common::SeedableGaussian noise_rng_; // 位置噪声采样器（按配置 seed 播种）
};

} // namespace sense_cone_bbox_pub
} // namespace hps
