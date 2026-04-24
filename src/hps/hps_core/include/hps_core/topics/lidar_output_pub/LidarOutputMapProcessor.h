#pragma once

#include <random>
#include <string>
#include <unordered_map>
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
    enum class ColorMode : uint8_t
    {
        Accurate = 0,
        PartialNoise = 1,
        NoColor = 2
    };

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

        // 颜色模式：
        // - accurate：保持真值颜色
        // - partial_noise：距离相关的部分颜色扰动模式
        // - no_color：统一输出 unknown(100)
        std::string color_mode = "accurate";

        struct PartialNoise
        {
            // 小于等于该距离时，颜色强制恢复正确且后续不再改变。
            double lock_correct_distance = 3.0;
            // 超过 lock_correct_distance 后的最小错误概率。
            double min_wrong_prob = 0.1;
            // 在 lidar.range_max 附近的最大错误概率。
            double max_wrong_prob = 0.6;
            // partial_noise 下对同一目标重新判定颜色的发布周期间隔。
            int recompute_interval_frames = 5;
        };

        PartialNoise partial_noise;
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
        double distance_to_vehicle = 0.0;
    };

    bool IsVisibleInLidar(const tf2::Vector3& p_map, const tf2::Transform& t_lidar_map) const;
    void ApplyNoiseInPlace(std::vector<VisibleCone>& visible_cones);
    void ApplyColorModeInPlace(std::vector<VisibleCone>& visible_cones);
    int ApplyPartialNoiseColorMode(uint32_t cone_id, int correct_label, double distance_to_vehicle);
    double ResolveDistanceBasedWrongProb(double distance_to_vehicle) const;
    int ResolveWrongColorLabel(int correct_label);
    static ColorMode ResolveColorMode(const std::string& color_mode_raw);

    std::vector<common::ConeRecord> map_data_world_;
    Config config_;
    bool has_config_ = false;
    ColorMode color_mode_ = ColorMode::Accurate;

    double range_min_sq_ = 0.0;
    double range_max_sq_ = 40.0 * 40.0;
    double tan_half_fov_ = 0.0;

    // 已经进入 /lidar_output 增量地图的目标 id。
    std::unordered_set<uint32_t> mapped_ids_;
    // 已经在近距离锁定为正确颜色的目标 id。
    std::unordered_set<uint32_t> color_locked_ids_;
    // 上一次输出到 /lidar_output 的标签，用于判断是否需要再次 upsert 更新颜色。
    std::unordered_map<uint32_t, int> last_output_labels_;
    // partial_noise 上一次为目标重新判定颜色时对应的发布周期序号。
    std::unordered_map<uint32_t, uint64_t> last_color_decision_frames_;
    std::vector<common::UpdateOp> generated_ops_;
    uint64_t current_frame_index_ = 0;

    // partial_noise 使用统一随机源，便于后续继续扩展 seed 配置。
    std::mt19937 rng_{std::random_device{}()};
    std::uniform_real_distribution<double> uniform01_{0.0, 1.0};
};

} // namespace lidar_output_pub
} // namespace hps
