#pragma once

#include <cstdint>
#include <random>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "has_core/common/MapTypes.hpp"

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>

namespace has
{
namespace lidar_output_pub
{

// 负责 lidar_output 的地图侧处理流程：
// 1) 接收整图数据
// 2) 接收/加载配置
// 3) 做可见范围裁减
// 4) 对裁减结果做颜色/位置等噪声处理
// 5) 输出本帧需要应用到地图上的总修改操作（UpdateOp）
class LidarOutputMapProcessor
{
public:
    enum class ClutterNoiseMode : uint8_t
    {
        None = 0,
        VisibleOffset = 1
    };

    enum class ColorMode : uint8_t
    {
        Accurate = 0,
        PartialNoise = 1,
        NoColor = 2
    };

    enum class PositionNoiseMode : uint8_t
    {
        None = 0,
        Normal = 1
    };

    enum class CropMode : uint8_t
    {
        Sector = 0,
        Rectangle = 1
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
        // 视野范围：相对雷达 +x 轴（车头方向）的方位角区间（度），0° 为车头、
        // +y 侧为正；支持非对称，如 [0.0, 60.0] 表示仅 +y 侧一半可见。
        double fov_min_deg = -60.0;
        double fov_max_deg = 60.0;
        // 可见区域形态：sector=扇形（range + fov_deg）；rectangle=矩形走廊。
        std::string crop_mode = "sector";

        // rectangle 模式参数：以雷达为起点沿 +x（车头）向前延伸的矩形走廊，
        // 沿车中轴 ±y 对称；该模式下忽略距离环与方位角区间。
        struct Rect
        {
            double length = 20.0;  // 沿 +x 向前延伸长度
            double width = 8.0;    // 横向全宽（半宽 = width/2）
        };

        Rect rect;

        struct ClutterNoise
        {
            // 杂桶模式：
            // - none：不生成杂桶
            // - visible_offset：围绕当前可见真桶随机偏移生成
            std::string mode = "none";

            struct VisibleOffset
            {
                // 每个当前可见真桶在当前周期生成一个杂桶的概率。
                double spawn_prob_per_visible_cone = 0.0;
                // 杂桶基础存活时间（单位：发布周期）。
                int ttl_frames_base = 5;
                // 在基础存活时间上额外叠加的随机周期数，范围为 [0, ttl_frames_random]。
                int ttl_frames_random = 0;
                // 杂桶 TTL 到期后，在真桶再次可见时触发删除判断的概率。
                double delete_prob_after_ttl = 1.0;
                // 杂桶相对真桶的最小偏移距离。
                double offset_distance_min = 0.5;
                // 杂桶相对真桶的最大偏移距离。
                double offset_distance_max = 1.5;
            };

            VisibleOffset visible_offset;
        };

        ClutterNoise clutter_noise;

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
            // 颜色噪声基础存活时间（单位：发布周期）。
            int ttl_frames_base = 5;
            // 在基础存活时间上额外叠加的随机周期数，范围为 [0, ttl_frames_random]。
            int ttl_frames_random = 0;
        };

        PartialNoise partial_noise;

        struct PositionNoise
        {
            // 位置噪声模式：
            // - none：不加位置噪声
            // - normal：对 map 坐标系位置叠加固定高斯噪声
            std::string mode = "none";

            // 固定整数 seed 时噪声序列可复现（A/B 对比）；-1 或缺省表示随机播种。
            // 当前供 TrackB 全局图的一次性噪声消费；增量建图路径的偏移缓存暂不随 seed 复现。
            int64_t seed = -1;

            struct Normal
            {
                // map 坐标系下 xyz 三轴位置噪声标准差。
                double stddev_x = 0.0;
                double stddev_y = 0.0;
                double stddev_z = 0.0;
            };

            Normal normal;
        };

        PositionNoise position_noise;
    };

    // 接口1：主节点传入整图数据（约定输入为 world 坐标系）。
    void SetMapData(const std::vector<common::ConeRecord>& map_data_world);

    // 接口2：主节点传入配置（来自 lidar_output_pub.yaml 的解析结果）。
    void SetConfig(const Config& config);

    // 核心处理：基于当前位姿做可见裁减 + 杂桶/颜色/位置噪声处理 + 生成总修改操作。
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
    void ApplyNoiseInPlace(
        std::vector<VisibleCone>& visible_cones, const tf2::Transform& t_vehicle_map);
    // 在当前可见真桶集合上处理杂桶生成、TTL 续期与删除。
    void ApplyClutterNoiseInPlace(
        std::vector<VisibleCone>& visible_cones, const tf2::Transform& t_vehicle_map);
    void ApplyColorModeInPlace(std::vector<VisibleCone>& visible_cones);
    void ApplyPositionNoiseInPlace(std::vector<VisibleCone>& visible_cones);
    // 在 partial_noise 模式下，根据距离与 TTL 状态决定当前颜色输出。
    common::ConeColor ApplyPartialNoiseColorMode(
        uint32_t cone_id, common::ConeColor correct_color, double distance_to_vehicle);
    // 根据距离计算当前目标应采用的错误颜色概率。
    double ResolveDistanceBasedWrongProb(double distance_to_vehicle) const;
    // 为当前目标生成一个错误颜色。
    common::ConeColor ResolveWrongColorLabel(common::ConeColor correct_color);
    // 计算新生成的杂桶应持续多少个发布周期。
    uint64_t SampleClutterLifetimeFrames();
    // 计算新生成的颜色噪声应持续多少个发布周期。
    uint64_t SamplePartialNoiseLifetimeFrames();
    static ClutterNoiseMode ResolveClutterNoiseMode(const std::string& clutter_noise_mode_raw);
    static ColorMode ResolveColorMode(const std::string& color_mode_raw);
    static PositionNoiseMode ResolvePositionNoiseMode(const std::string& position_noise_mode_raw);
    static CropMode ResolveCropMode(const std::string& crop_mode_raw);

    // 杂桶状态：记录杂桶 id、本体数据以及它的过期发布周期。
    struct ActiveClutterState
    {
        uint32_t clutter_id = 0;
        common::ConeRecord clutter_cone_in_map;
        uint64_t expire_frame_index = 0;
    };

    // 位置噪声偏移缓存：每个锥桶首次生成后保持不变。
    struct PositionNoiseOffset
    {
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
    };

    // 颜色噪声状态：记录当前错误颜色以及它的过期发布周期。
    struct ColorNoiseState
    {
        common::ConeColor noisy_color = common::ConeColor::Unknown;
        uint64_t expire_frame_index = 0;
    };

    // 原始真值地图与运行配置。
    std::vector<common::ConeRecord> map_data_world_;
    Config config_;
    bool has_config_ = false;
    ClutterNoiseMode clutter_noise_mode_ = ClutterNoiseMode::None;
    ColorMode color_mode_ = ColorMode::Accurate;
    PositionNoiseMode position_noise_mode_ = PositionNoiseMode::None;
    CropMode crop_mode_ = CropMode::Sector;
    uint32_t first_generated_cone_id_ = 1;
    uint32_t next_generated_cone_id_ = 1;

    // 视场裁剪相关缓存参数。
    double range_min_sq_ = 0.0;
    double range_max_sq_ = 40.0 * 40.0;
    // 视野方位角区间（弧度），按 atan2 主值域 [-π, π] 判断，不跨 ±180°。
    double fov_min_rad_ = -M_PI / 3.0;
    double fov_max_rad_ = M_PI / 3.0;
    // 矩形走廊缓存：前向长度与横向半宽。
    double rect_length_ = 20.0;
    double rect_half_width_ = 4.0;

    // 地图演化状态：记录哪些目标已经被输出到 /lidar_output。
    std::unordered_set<uint32_t> mapped_ids_;

    // 杂桶状态：按真桶 id 记录当前活跃杂桶。
    std::unordered_map<uint32_t, ActiveClutterState> active_clutter_states_;

    // 颜色噪声状态：记录已锁定正确颜色的目标以及当前活跃的颜色噪声。
    std::unordered_set<uint32_t> color_locked_ids_;
    std::unordered_map<uint32_t, ColorNoiseState> active_color_noise_states_;
    // 上一次输出到 /lidar_output 的颜色，用于判断是否需要再次 upsert 更新颜色。
    std::unordered_map<uint32_t, common::ConeColor> last_output_labels_;

    // 位置噪声状态：每个锥桶首次生成的位置噪声偏移，生成后保持不变。
    std::unordered_map<uint32_t, PositionNoiseOffset> position_noise_offsets_;

    // 当前帧输出缓存与帧序号。
    std::vector<common::UpdateOp> generated_ops_;
    uint64_t current_frame_index_ = 0;

    // 随机源：颜色噪声与位置噪声共用，便于后续继续扩展 seed 配置。
    std::mt19937 rng_{std::random_device{}()};
    std::uniform_real_distribution<double> uniform01_{0.0, 1.0};
    std::normal_distribution<double> normal01_{0.0, 1.0};
};

} // namespace lidar_output_pub
} // namespace has
