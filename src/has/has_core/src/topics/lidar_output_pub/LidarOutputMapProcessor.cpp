#include "has_core/topics/lidar_output_pub/LidarOutputMapProcessor.h"

#include <cctype>
#include <algorithm>
#include <cmath>

namespace has
{
namespace lidar_output_pub
{

void LidarOutputMapProcessor::SetMapData(const std::vector<common::ConeRecord>& map_data_world)
{
    map_data_world_ = map_data_world;

    uint32_t max_cone_id = 0;
    for (const auto& cone : map_data_world_)
    {
        max_cone_id = std::max(max_cone_id, cone.id);
    }

    first_generated_cone_id_ = max_cone_id + 1;
    next_generated_cone_id_ = first_generated_cone_id_;
}

void LidarOutputMapProcessor::SetConfig(const Config& config)
{
    config_ = config;
    has_config_ = true;
    clutter_noise_mode_ = ResolveClutterNoiseMode(config_.clutter_noise.mode);
    color_mode_ = ResolveColorMode(config_.color_mode);
    position_noise_mode_ = ResolvePositionNoiseMode(config_.position_noise.mode);
    crop_mode_ = ResolveCropMode(config_.crop_mode);

    config_.clutter_noise.visible_offset.spawn_prob_per_visible_cone = std::clamp(
        config_.clutter_noise.visible_offset.spawn_prob_per_visible_cone, 0.0, 1.0);
    config_.clutter_noise.visible_offset.ttl_frames_base = std::max(
        1, config_.clutter_noise.visible_offset.ttl_frames_base);
    config_.clutter_noise.visible_offset.ttl_frames_random = std::max(
        0, config_.clutter_noise.visible_offset.ttl_frames_random);
    config_.clutter_noise.visible_offset.delete_prob_after_ttl = std::clamp(
        config_.clutter_noise.visible_offset.delete_prob_after_ttl, 0.0, 1.0);
    config_.clutter_noise.visible_offset.offset_distance_min = std::max(
        0.0, config_.clutter_noise.visible_offset.offset_distance_min);
    config_.clutter_noise.visible_offset.offset_distance_max = std::max(
        0.0, config_.clutter_noise.visible_offset.offset_distance_max);
    if (config_.clutter_noise.visible_offset.offset_distance_max <
        config_.clutter_noise.visible_offset.offset_distance_min)
    {
        config_.clutter_noise.visible_offset.offset_distance_max =
            config_.clutter_noise.visible_offset.offset_distance_min;
    }

    config_.partial_noise.lock_correct_distance = std::max(0.0, config_.partial_noise.lock_correct_distance);
    config_.partial_noise.min_wrong_prob = std::clamp(config_.partial_noise.min_wrong_prob, 0.0, 1.0);
    config_.partial_noise.max_wrong_prob = std::clamp(config_.partial_noise.max_wrong_prob, 0.0, 1.0);
    if (config_.partial_noise.max_wrong_prob < config_.partial_noise.min_wrong_prob)
    {
        config_.partial_noise.max_wrong_prob = config_.partial_noise.min_wrong_prob;
    }
    config_.partial_noise.ttl_frames_base = std::max(1, config_.partial_noise.ttl_frames_base);
    config_.partial_noise.ttl_frames_random = std::max(0, config_.partial_noise.ttl_frames_random);
    config_.position_noise.normal.stddev_x = std::max(0.0, config_.position_noise.normal.stddev_x);
    config_.position_noise.normal.stddev_y = std::max(0.0, config_.position_noise.normal.stddev_y);
    config_.position_noise.normal.stddev_z = std::max(0.0, config_.position_noise.normal.stddev_z);

    // 视野区间合法化：min > max 时交换，保证闭区间 [min, max] 语义。
    if (config_.fov_max_deg < config_.fov_min_deg)
    {
        std::swap(config_.fov_min_deg, config_.fov_max_deg);
    }

    range_min_sq_ = config_.range_min * config_.range_min;
    range_max_sq_ = config_.range_max * config_.range_max;
    fov_min_rad_ = config_.fov_min_deg * M_PI / 180.0;
    fov_max_rad_ = config_.fov_max_deg * M_PI / 180.0;

    // 矩形走廊参数合法化：长度/宽度下限为 0，缓存半宽。
    config_.rect.length = std::max(0.0, config_.rect.length);
    config_.rect.width = std::max(0.0, config_.rect.width);
    rect_length_ = config_.rect.length;
    rect_half_width_ = config_.rect.width * 0.5;
}

LidarOutputMapProcessor::ClutterNoiseMode LidarOutputMapProcessor::ResolveClutterNoiseMode(
    const std::string& clutter_noise_mode_raw)
{
    std::string mode = clutter_noise_mode_raw;
    for (char& ch : mode)
    {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }

    if (mode == "visible_offset")
    {
        return ClutterNoiseMode::VisibleOffset;
    }
    return ClutterNoiseMode::None;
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

LidarOutputMapProcessor::PositionNoiseMode LidarOutputMapProcessor::ResolvePositionNoiseMode(
    const std::string& position_noise_mode_raw)
{
    std::string mode = position_noise_mode_raw;
    for (char& ch : mode)
    {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }

    if (mode == "normal")
    {
        return PositionNoiseMode::Normal;
    }
    return PositionNoiseMode::None;
}

LidarOutputMapProcessor::CropMode LidarOutputMapProcessor::ResolveCropMode(
    const std::string& crop_mode_raw)
{
    std::string mode = crop_mode_raw;
    for (char& ch : mode)
    {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }

    if (mode == "rectangle")
    {
        return CropMode::Rectangle;
    }
    return CropMode::Sector;
}

bool LidarOutputMapProcessor::IsVisibleInLidar(const tf2::Vector3& p_map, const tf2::Transform& t_lidar_map) const
{
    const tf2::Vector3 p_lidar = t_lidar_map * p_map;
    const double x = p_lidar.x();
    const double y = p_lidar.y();
    const double z = p_lidar.z();

    // 矩形走廊：以雷达为起点沿 +x 向前延伸 length、横向 ±半宽（沿车中轴 ±y 对称），
    // 在 xy 平面判断，忽略距离环与方位角区间。
    if (crop_mode_ == CropMode::Rectangle)
    {
        return x >= 0.0 && x <= rect_length_ && std::abs(y) <= rect_half_width_;
    }

    // 扇形：距离环 + 方位角区间（z 参与距离计算）。
    const double range_sq = x * x + y * y + z * z;
    if (range_sq < range_min_sq_ || range_sq > range_max_sq_)
    {
        return false;
    }

    // 方位角区间判断：雷达系 +x 为 0°、+y 侧为正；
    // 仅支持不跨 ±180°（atan2 主值域）的区间，如 [-60°, 60°] 或 [0°, 60°]。
    const double bearing_rad = std::atan2(y, x);
    return bearing_rad >= fov_min_rad_ && bearing_rad <= fov_max_rad_;
}

void LidarOutputMapProcessor::ApplyNoiseInPlace(
    std::vector<VisibleCone>& visible_cones, const tf2::Transform& t_vehicle_map)
{
    // 当前噪声入口先用于处理杂桶逻辑；
    // 未来若继续扩展其他噪声模式，也统一从这里接入。
    ApplyClutterNoiseInPlace(visible_cones, t_vehicle_map);
}

void LidarOutputMapProcessor::ApplyClutterNoiseInPlace(
    std::vector<VisibleCone>& visible_cones, const tf2::Transform& t_vehicle_map)
{
    if (clutter_noise_mode_ != ClutterNoiseMode::VisibleOffset)
    {
        return;
    }

    const size_t true_visible_count = visible_cones.size();
    for (size_t i = 0; i < true_visible_count; ++i)
    {
        const VisibleCone& visible_true_cone = visible_cones[i];
        const uint32_t source_cone_id = visible_true_cone.cone_in_map.id;

        auto active_clutter_it = active_clutter_states_.find(source_cone_id);
        if (active_clutter_it != active_clutter_states_.end())
        {
            ActiveClutterState& active_clutter = active_clutter_it->second;

            if (current_frame_index_ > active_clutter.expire_frame_index)
            {
                if (uniform01_(rng_) < config_.clutter_noise.visible_offset.delete_prob_after_ttl)
                {
                    const uint32_t clutter_id = active_clutter.clutter_id;

                    common::UpdateOp erase_op;
                    erase_op.type = common::UpdateType::Erase;
                    erase_op.id = clutter_id;
                    generated_ops_.push_back(erase_op);

                    mapped_ids_.erase(clutter_id);
                    color_locked_ids_.erase(clutter_id);
                    active_color_noise_states_.erase(clutter_id);
                    last_output_labels_.erase(clutter_id);
                    position_noise_offsets_.erase(clutter_id);
                    active_clutter_states_.erase(active_clutter_it);
                    continue;
                }

                const uint64_t lifetime_frames = SampleClutterLifetimeFrames();
                active_clutter.expire_frame_index = current_frame_index_ + lifetime_frames - 1;
            }

            const tf2::Vector3 clutter_pos(
                active_clutter.clutter_cone_in_map.pose.position.x,
                active_clutter.clutter_cone_in_map.pose.position.y,
                active_clutter.clutter_cone_in_map.pose.position.z);
            const tf2::Vector3 clutter_pos_vehicle = t_vehicle_map * clutter_pos;
            visible_cones.push_back(VisibleCone{
                active_clutter.clutter_cone_in_map,
                clutter_pos_vehicle.length()});
            continue;
        }

        if (uniform01_(rng_) >= config_.clutter_noise.visible_offset.spawn_prob_per_visible_cone)
        {
            continue;
        }

        std::uniform_real_distribution<double> angle_dist(-M_PI, M_PI);
        std::uniform_real_distribution<double> offset_dist(
            config_.clutter_noise.visible_offset.offset_distance_min,
            config_.clutter_noise.visible_offset.offset_distance_max);

        common::ConeRecord clutter_cone = visible_true_cone.cone_in_map;
        clutter_cone.id = next_generated_cone_id_++;

        const double offset_angle = angle_dist(rng_);
        const double offset_distance = offset_dist(rng_);
        clutter_cone.pose.position.x += offset_distance * std::cos(offset_angle);
        clutter_cone.pose.position.y += offset_distance * std::sin(offset_angle);

        const uint64_t lifetime_frames = SampleClutterLifetimeFrames();
        active_clutter_states_[source_cone_id] = ActiveClutterState{
            clutter_cone.id,
            clutter_cone,
            current_frame_index_ + lifetime_frames - 1};

        const tf2::Vector3 clutter_pos(
            clutter_cone.pose.position.x,
            clutter_cone.pose.position.y,
            clutter_cone.pose.position.z);
        const tf2::Vector3 clutter_pos_vehicle = t_vehicle_map * clutter_pos;
        visible_cones.push_back(VisibleCone{clutter_cone, clutter_pos_vehicle.length()});
    }
}

uint64_t LidarOutputMapProcessor::SampleClutterLifetimeFrames()
{
    std::uniform_int_distribution<int> extra_frames_dist(0, config_.clutter_noise.visible_offset.ttl_frames_random);
    return static_cast<uint64_t>(config_.clutter_noise.visible_offset.ttl_frames_base + extra_frames_dist(rng_));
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
                visible.cone_in_map.color = common::ConeColor::Unknown;
            }
            return;

        case ColorMode::PartialNoise:
            for (auto& visible : visible_cones)
            {
                visible.cone_in_map.color = ApplyPartialNoiseColorMode(
                    visible.cone_in_map.id,
                    visible.cone_in_map.color,
                    visible.distance_to_vehicle);
            }
            return;
    }
}

uint64_t LidarOutputMapProcessor::SamplePartialNoiseLifetimeFrames()
{
    std::uniform_int_distribution<int> extra_frames_dist(0, config_.partial_noise.ttl_frames_random);
    return static_cast<uint64_t>(config_.partial_noise.ttl_frames_base + extra_frames_dist(rng_));
}

void LidarOutputMapProcessor::ApplyPositionNoiseInPlace(std::vector<VisibleCone>& visible_cones)
{
    if (position_noise_mode_ != PositionNoiseMode::Normal)
    {
        return;
    }

    for (auto& visible : visible_cones)
    {
        auto offset_it = position_noise_offsets_.find(visible.cone_in_map.id);
        if (offset_it == position_noise_offsets_.end())
        {
            PositionNoiseOffset offset;
            offset.x = normal01_(rng_) * config_.position_noise.normal.stddev_x;
            offset.y = normal01_(rng_) * config_.position_noise.normal.stddev_y;
            offset.z = normal01_(rng_) * config_.position_noise.normal.stddev_z;
            offset_it = position_noise_offsets_.emplace(visible.cone_in_map.id, offset).first;
        }

        visible.cone_in_map.pose.position.x += offset_it->second.x;
        visible.cone_in_map.pose.position.y += offset_it->second.y;
        visible.cone_in_map.pose.position.z += offset_it->second.z;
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

common::ConeColor LidarOutputMapProcessor::ResolveWrongColorLabel(common::ConeColor correct_color)
{
    if (correct_color == common::ConeColor::Unknown)
    {
        return common::ConeColor::Unknown;
    }

    constexpr common::ConeColor kColorOptions[] = {
        common::ConeColor::Red, common::ConeColor::Blue, common::ConeColor::Yellow};
    common::ConeColor alternatives[2] = {common::ConeColor::Unknown, common::ConeColor::Unknown};
    size_t count = 0;
    for (const common::ConeColor color : kColorOptions)
    {
        if (color == correct_color)
        {
            continue;
        }
        alternatives[count++] = color;
    }

    if (count == 0)
    {
        return common::ConeColor::Unknown;
    }
    return alternatives[uniform01_(rng_) < 0.5 ? 0 : 1];
}

common::ConeColor LidarOutputMapProcessor::ApplyPartialNoiseColorMode(
    uint32_t cone_id, common::ConeColor correct_color, double distance_to_vehicle)
{
    if (correct_color == common::ConeColor::Unknown)
    {
        active_color_noise_states_.erase(cone_id);
        return common::ConeColor::Unknown;
    }

    if (color_locked_ids_.find(cone_id) != color_locked_ids_.end())
    {
        return correct_color;
    }

    if (distance_to_vehicle <= config_.partial_noise.lock_correct_distance)
    {
        color_locked_ids_.insert(cone_id);
        active_color_noise_states_.erase(cone_id);
        return correct_color;
    }

    // TTL 生效期间保持当前错误颜色不变；
    // 若目标暂时不可见，则本函数不会被调用，因此会自然满足“再次可见时再重判”的语义。
    const auto active_noise_it = active_color_noise_states_.find(cone_id);
    if (active_noise_it != active_color_noise_states_.end() &&
        current_frame_index_ <= active_noise_it->second.expire_frame_index)
    {
        return active_noise_it->second.noisy_color;
    }

    active_color_noise_states_.erase(cone_id);

    if (uniform01_(rng_) >= ResolveDistanceBasedWrongProb(distance_to_vehicle))
    {
        return correct_color;
    }

    // 错误颜色语义：
    // 50% 置为 unknown，50% 置为其他颜色之一。
    if (uniform01_(rng_) < 0.5)
    {
        const uint64_t lifetime_frames = SamplePartialNoiseLifetimeFrames();
        const common::ConeColor noisy_color = common::ConeColor::Unknown;
        active_color_noise_states_[cone_id] = ColorNoiseState{
            noisy_color,
            current_frame_index_ + lifetime_frames - 1};
        return noisy_color;
    }

    const uint64_t lifetime_frames = SamplePartialNoiseLifetimeFrames();
    const common::ConeColor noisy_color = ResolveWrongColorLabel(correct_color);
    active_color_noise_states_[cone_id] = ColorNoiseState{
        noisy_color,
        current_frame_index_ + lifetime_frames - 1};
    return noisy_color;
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

    // 第二部分：先对当前可见真桶处理杂桶噪声。
    ApplyNoiseInPlace(visible_cones, t_vehicle_map);

    // 第三部分：按颜色模式处理标签。
    ApplyColorModeInPlace(visible_cones);

    // 第四部分：在所有其他噪声处理之后，再叠加最终的位置噪声。
    ApplyPositionNoiseInPlace(visible_cones);

    // 第五部分：汇总“总修改操作”。
    // 增量建图策略：首次看到就入图，后续重复看到不再更新。
    for (const auto& visible : visible_cones)
    {
        const auto label_it = last_output_labels_.find(visible.cone_in_map.id);
        const bool has_seen_before = mapped_ids_.find(visible.cone_in_map.id) != mapped_ids_.end();
        const bool label_changed = label_it == last_output_labels_.end() ||
            label_it->second != visible.cone_in_map.color;

        if (has_seen_before && !label_changed)
        {
            continue;
        }

        mapped_ids_.insert(visible.cone_in_map.id);
        last_output_labels_[visible.cone_in_map.id] = visible.cone_in_map.color;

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
    active_clutter_states_.clear();
    color_locked_ids_.clear();
    active_color_noise_states_.clear();
    last_output_labels_.clear();
    position_noise_offsets_.clear();
    generated_ops_.clear();
    current_frame_index_ = 0;
    next_generated_cone_id_ = first_generated_cone_id_;
}

} // namespace lidar_output_pub
} // namespace has
