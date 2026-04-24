#include "hps_core/topics/lidar_output_pub/LidarOutputMapProcessor.h"

#include <cctype>
#include <algorithm>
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
    color_mode_ = ResolveColorMode(config_.color_mode);

    config_.partial_noise.lock_correct_distance = std::max(0.0, config_.partial_noise.lock_correct_distance);
    config_.partial_noise.min_wrong_prob = std::clamp(config_.partial_noise.min_wrong_prob, 0.0, 1.0);
    config_.partial_noise.max_wrong_prob = std::clamp(config_.partial_noise.max_wrong_prob, 0.0, 1.0);
    if (config_.partial_noise.max_wrong_prob < config_.partial_noise.min_wrong_prob)
    {
        config_.partial_noise.max_wrong_prob = config_.partial_noise.min_wrong_prob;
    }
    config_.partial_noise.recompute_interval_frames = std::max(1, config_.partial_noise.recompute_interval_frames);

    range_min_sq_ = config_.range_min * config_.range_min;
    range_max_sq_ = config_.range_max * config_.range_max;
    tan_half_fov_ = std::tan(config_.fov_deg * 0.5 * M_PI / 180.0);
}

LidarOutputMapProcessor::ColorMode LidarOutputMapProcessor::ResolveColorMode(const std::string& color_mode_raw)
{
    std::string mode = color_mode_raw;
    for (char& ch : mode)
    {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }

    if (mode == "no_color")
    {
        return ColorMode::NoColor;
    }
    if (mode == "partial_noise")
    {
        return ColorMode::PartialNoise;
    }
    return ColorMode::Accurate;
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

void LidarOutputMapProcessor::ApplyColorModeInPlace(std::vector<VisibleCone>& visible_cones)
{
    switch (color_mode_)
    {
        case ColorMode::Accurate:
            return;

        case ColorMode::NoColor:
            for (auto& visible : visible_cones)
            {
                visible.cone_in_map.label = 100;
            }
            return;

        case ColorMode::PartialNoise:
            for (auto& visible : visible_cones)
            {
                visible.cone_in_map.label = ApplyPartialNoiseColorMode(
                    visible.cone_in_map.id,
                    visible.cone_in_map.label,
                    visible.distance_to_vehicle);
            }
            return;
    }
}

double LidarOutputMapProcessor::ResolveDistanceBasedWrongProb(double distance_to_vehicle) const
{
    if (distance_to_vehicle <= config_.partial_noise.lock_correct_distance)
    {
        return 0.0;
    }

    const double denom = std::max(1e-9, config_.range_max - config_.partial_noise.lock_correct_distance);
    const double normalized = std::clamp(
        (distance_to_vehicle - config_.partial_noise.lock_correct_distance) / denom,
        0.0,
        1.0);
    return config_.partial_noise.min_wrong_prob +
        normalized * (config_.partial_noise.max_wrong_prob - config_.partial_noise.min_wrong_prob);
}

int LidarOutputMapProcessor::ResolveWrongColorLabel(int correct_label)
{
    if (correct_label < 0 || correct_label > 2)
    {
        return 100;
    }

    constexpr int kColorLabels[] = {0, 1, 2};
    int alternatives[2] = {100, 100};
    size_t count = 0;
    for (const int label : kColorLabels)
    {
        if (label == correct_label)
        {
            continue;
        }
        alternatives[count++] = label;
    }

    if (count == 0)
    {
        return 100;
    }
    return alternatives[uniform01_(rng_) < 0.5 ? 0 : 1];
}

int LidarOutputMapProcessor::ApplyPartialNoiseColorMode(
    uint32_t cone_id, int correct_label, double distance_to_vehicle)
{
    if (correct_label == 100)
    {
        return 100;
    }

    if (color_locked_ids_.find(cone_id) != color_locked_ids_.end())
    {
        return correct_label;
    }

    if (distance_to_vehicle <= config_.partial_noise.lock_correct_distance)
    {
        color_locked_ids_.insert(cone_id);
        last_color_decision_frames_[cone_id] = current_frame_index_;
        return correct_label;
    }

    const auto last_decision_it = last_color_decision_frames_.find(cone_id);
    if (last_decision_it != last_color_decision_frames_.end())
    {
        const uint64_t frames_since_last_decision = current_frame_index_ - last_decision_it->second;
        if (frames_since_last_decision < static_cast<uint64_t>(config_.partial_noise.recompute_interval_frames))
        {
            const auto last_label_it = last_output_labels_.find(cone_id);
            if (last_label_it != last_output_labels_.end())
            {
                return last_label_it->second;
            }
        }
    }

    last_color_decision_frames_[cone_id] = current_frame_index_;

    if (uniform01_(rng_) >= ResolveDistanceBasedWrongProb(distance_to_vehicle))
    {
        return correct_label;
    }

    // 错误颜色语义：
    // 50% 置为 unknown(100)，50% 置为其他颜色之一。
    if (uniform01_(rng_) < 0.5)
    {
        return 100;
    }
    return ResolveWrongColorLabel(correct_label);
}

void LidarOutputMapProcessor::ProcessFrame(const tf2::Transform& t_world_map, const tf2::Transform& t_world_vehicle)
{
    generated_ops_.clear();
    if (!has_config_)
    {
        return;
    }
    ++current_frame_index_;

    const tf2::Transform t_map_world = t_world_map.inverse();
    const tf2::Transform t_map_vehicle = t_map_world * t_world_vehicle;
    const tf2::Transform t_vehicle_map = t_map_vehicle.inverse();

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
        const tf2::Vector3 p_vehicle = t_vehicle_map * p_map;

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

        visible_cones.push_back(VisibleCone{cone_map, p_vehicle.length()});
    }

    // 第二部分：对可见裁减结果做噪声处理（当前占位）。
    ApplyNoiseInPlace(visible_cones);

    // 第三部分：按颜色模式处理标签。
    ApplyColorModeInPlace(visible_cones);

    // 第四部分：汇总“总修改操作”。
    // 增量建图策略：首次看到就入图，后续重复看到不再更新。
    for (const auto& visible : visible_cones)
    {
        const auto label_it = last_output_labels_.find(visible.cone_in_map.id);
        const bool has_seen_before = mapped_ids_.find(visible.cone_in_map.id) != mapped_ids_.end();
        const bool label_changed = label_it == last_output_labels_.end() ||
            label_it->second != visible.cone_in_map.label;

        if (has_seen_before && !label_changed)
        {
            continue;
        }

        mapped_ids_.insert(visible.cone_in_map.id);
        last_output_labels_[visible.cone_in_map.id] = visible.cone_in_map.label;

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
    color_locked_ids_.clear();
    last_output_labels_.clear();
    last_color_decision_frames_.clear();
    generated_ops_.clear();
    current_frame_index_ = 0;
}

} // namespace lidar_output_pub
} // namespace hps
