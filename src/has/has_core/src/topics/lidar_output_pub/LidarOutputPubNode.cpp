#include "has_core/topics/lidar_output_pub/LidarOutputPubNode.h"
#include "has_core/common/TrackProvider.hpp"
#include "has_core/common/MapTypesRos.hpp"
#include "has_core/common/NoiseModel.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cinttypes>
#include <functional>
#include <iterator>
#include <string>

#include <jsk_recognition_msgs/msg/bounding_box.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <yaml-cpp/yaml.h>

namespace has
{
namespace
{

} // namespace

LidarOutputPubNode::LidarOutputPubNode() : common::ManagedNode("lidar_output_pub_node")
{
    RCLCPP_DEBUG(this->get_logger(), "LidarOutputPubNode has been started.");
    t_world_map_.setIdentity();
    t_world_vehicle_.setIdentity();

    // 统一按 publish_rate 定时发布（参数经基类声明 + 校验回退）
    publish_rate_hz_ = DeclarePublishRate();
    topic_name_ = DeclareTopicName(topic_name_);

    // 仅用于给 /lidar_output.header.stamp 对齐 /sim/odom 时间戳。
    sim_odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/sim/odom", 10,
        std::bind(&LidarOutputPubNode::OnSimOdom, this, std::placeholders::_1));

    auto tf_static_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    tf_static_sub_ = this->create_subscription<tf2_msgs::msg::TFMessage>(
        "/tf_static", tf_static_qos,
        std::bind(&LidarOutputPubNode::OnTfStatic, this, std::placeholders::_1));

    racecar_event_sub_ = this->create_subscription<std_msgs::msg::String>(
        "/core/racecar_event", 10,
        std::bind(&LidarOutputPubNode::OnRacecarEvent, this, std::placeholders::_1));

    lidar_output_pub_ = this->create_publisher<lidar_msgs::msg::LidarOutput>(topic_name_, 10);
    publish_timer_ = rclcpp::create_timer(
        this->get_node_base_interface(), this->get_node_timers_interface(),
        this->get_clock(), rclcpp::Duration(std::chrono::milliseconds(1000 / publish_rate_hz_)),
        std::bind(&LidarOutputPubNode::OnPublishTimer, this));

    // 先加载配置（TrackB 一次性噪声需要 position_noise 参数），再按模式构建初始图。
    if (!LoadProcessorConfig())
    {
        RCLCPP_WARN(this->get_logger(), "Failed to load lidar_output_pub.yaml config, using defaults.");
    }
    if (!LoadInitialMapFromJson())
    {
        RCLCPP_WARN(this->get_logger(), "Failed to load initial map json, publishing empty %s.",
            topic_name_.c_str());
    }
    LoadDelayConfig(); // 读取输出延迟配置（lidar_output_pub.yaml 的 delay 段）

    RCLCPP_INFO(this->get_logger(),
        "Publishing %s at %d Hz.",
        topic_name_.c_str(), publish_rate_hz_);
}

void LidarOutputPubNode::OnSimOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    tf2::Quaternion q(
        msg->pose.pose.orientation.x,
        msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z,
        msg->pose.pose.orientation.w);
    tf2::Vector3 t(
        msg->pose.pose.position.x,
        msg->pose.pose.position.y,
        msg->pose.pose.position.z);

    std::lock_guard<std::mutex> lock(state_mutex_);
    t_world_vehicle_ = tf2::Transform(q, t);
    has_world_to_vehicle_pose_ = true;
    latest_odom_stamp_ = msg->header.stamp;
    has_odom_stamp_ = true;
}

void LidarOutputPubNode::OnTfStatic(const tf2_msgs::msg::TFMessage::SharedPtr msg)
{
    for (const auto& tf : msg->transforms)
    {
        if (tf.header.frame_id == "world" && tf.child_frame_id == "map")
        {
            tf2::Quaternion q(
                tf.transform.rotation.x,
                tf.transform.rotation.y,
                tf.transform.rotation.z,
                tf.transform.rotation.w);
            tf2::Vector3 t(
                tf.transform.translation.x,
                tf.transform.translation.y,
                tf.transform.translation.z);

            std::lock_guard<std::mutex> lock(state_mutex_);
            t_world_map_ = tf2::Transform(q, t);
            has_world_to_map_tf_ = true;
            return;
        }
    }
}

void LidarOutputPubNode::OnRacecarEvent(const std_msgs::msg::String::SharedPtr msg)
{
    if (msg->data != "RESET")
    {
        return;
    }

    if (global_map_mode_)
    {
        // TrackB（定位）：全局图为静态数据，RESET 不重建、不清空，
        // 仅重置车辆位姿/里程计状态并丢弃重置前滞留的延迟消息。
        std::lock_guard<std::mutex> lock(state_mutex_);
        has_world_to_vehicle_pose_ = false;
        has_odom_stamp_ = false;
        t_world_vehicle_.setIdentity();
        delay_clear_requested_ = true;
        return;
    }

    map_processor_.ResetIncrementalMap();

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        // RESET 后清空增量建图结果，并等待新的里程计时间戳驱动发布。
        cone_table_.clear();
        publish_order_.clear();
        pending_ops_.clear();
        cached_output_msg_ = lidar_msgs::msg::LidarOutput{};
        dirty_ = true;
        has_world_to_vehicle_pose_ = false;
        has_odom_stamp_ = false;
        t_world_vehicle_.setIdentity();
        // 丢弃延迟缓冲中重置前滞留的消息（由发布线程在下一 tick 清除）。
        delay_clear_requested_ = true;
    }
}

bool LidarOutputPubNode::LoadInitialMapFromJson()
{
    common::TrackProvider store;
    const auto [ok, err] = store.Load();
    if (!ok)
    {
        RCLCPP_ERROR(this->get_logger(), "Load map json failed: %s", err.c_str());
        return false;
    }

    // 建图/定位模式：TrackB（定位）输出静态全局图，TrackA（建图）走增量建图。
    global_map_mode_ = (store.GetTrackMode() == common::TrackMode::TrackB);
    if (global_map_mode_)
    {
        return BuildGlobalMapFromTrack(store);
    }

    // 仅将整图传入 Processor；主存储由 Processor 每帧产生的 UpdateOp 驱动。
    map_processor_.SetMapData(store.GetCones(common::Frame::World));

    RCLCPP_INFO(this->get_logger(), "Loaded %zu cones into memory from json.", store.GetCones(common::Frame::World).size());
    return true;
}

bool LidarOutputPubNode::BuildGlobalMapFromTrack(const common::TrackProvider& store)
{
    // TrackB（定位）：/lidar_output 直接输出全量全局图（map 系，从 TrackProvider 读取），
    // 仅启动时施加一次性位置噪声（per-cone 固定偏移，SeedableGaussian 可复现），
    // 之后恒定不变——定位场景的地图是已建好的静态数据，不做增量建图。
    const auto& position_noise = config_.position_noise;
    common::SeedableGaussian noise_rng(
        position_noise.seed >= 0
            ? std::optional<uint32_t>(static_cast<uint32_t>(position_noise.seed))
            : std::nullopt);

    std::lock_guard<std::mutex> lock(state_mutex_);
    cone_table_.clear();
    publish_order_.clear();
    for (const auto& cone : store.GetCones(common::Frame::Map))
    {
        common::ConeRecord noisy = cone;
        noisy.pose.position.x += noise_rng.Sample(position_noise.normal.stddev_x);
        noisy.pose.position.y += noise_rng.Sample(position_noise.normal.stddev_y);
        noisy.pose.position.z += noise_rng.Sample(position_noise.normal.stddev_z);
        cone_table_.emplace(noisy.id, noisy);
        publish_order_.push_back(noisy.id);
    }
    pending_ops_.clear();
    dirty_ = true;

    RCLCPP_INFO(this->get_logger(),
        "TrackB global map: %zu cones (one-shot position noise, seed=%" PRId64 ").",
        publish_order_.size(), static_cast<int64_t>(position_noise.seed));
    return true;
}

bool LidarOutputPubNode::LoadProcessorConfig()
{
    auto config_opt = LoadPackageYaml("has_core", "lidar_output_pub.yaml");
    if (!config_opt)
    {
        return false;
    }
    const YAML::Node root = *config_opt;

    if (!root["lidar"])
    {
        RCLCPP_ERROR(this->get_logger(), "Config missing key: lidar");
        return false;
    }

    const auto lidar = root["lidar"];

    // 雷达挂载唯一真源：racecar.yaml sensors.lidar（相对 base_link/CG），
    // 与 xacro / TFPubNode 同源，禁止在本地 yaml 保留副本。
    auto mount_opt = LoadPackageYaml("has_description", "racecar.yaml");
    if (!mount_opt || !(*mount_opt)["sensors"] || !(*mount_opt)["sensors"]["lidar"])
    {
        RCLCPP_ERROR(this->get_logger(), "racecar.yaml missing sensors.lidar (vehicle mount source).");
        return false;
    }
    const auto mount = (*mount_opt)["sensors"]["lidar"];

    lidar_output_pub::LidarOutputMapProcessor::Config cfg;
    cfg.mount.x = mount["x"].as<double>();
    cfg.mount.y = mount["y"].as<double>();
    cfg.mount.z = mount["z"].as<double>();
    cfg.mount.yaw = mount["yaw"].as<double>();
    cfg.range_min = lidar["range_min"].as<double>();
    cfg.range_max = lidar["range_max"].as<double>();
    // 视野范围：必填 [min_deg, max_deg] 方位角区间（度），支持非对称；
    // 旧单值格式（总张角）已废弃，不再兼容。
    if (!lidar["fov_deg"] || !lidar["fov_deg"].IsSequence() || lidar["fov_deg"].size() != 2)
    {
        RCLCPP_ERROR(this->get_logger(),
            "lidar.fov_deg 必须为两个角的列表 [min_deg, max_deg]（如 [-60.0, 60.0]）。");
        return false;
    }
    cfg.fov_min_deg = lidar["fov_deg"][0].as<double>();
    cfg.fov_max_deg = lidar["fov_deg"][1].as<double>();
    if (lidar["crop_mode"])
    {
        cfg.crop_mode = lidar["crop_mode"].as<std::string>();
    }
    if (lidar["rect"])
    {
        const auto rect = lidar["rect"];
        if (rect["length"])
        {
            cfg.rect.length = rect["length"].as<double>();
        }
        if (rect["width"])
        {
            cfg.rect.width = rect["width"].as<double>();
        }
    }

    if (root["clutter_noise"])
    {
        const auto clutter_noise = root["clutter_noise"];
        if (clutter_noise["mode"])
        {
            cfg.clutter_noise.mode = clutter_noise["mode"].as<std::string>();
        }
        if (clutter_noise["visible_offset"])
        {
            const auto visible_offset = clutter_noise["visible_offset"];
            if (visible_offset["spawn_prob_per_visible_cone"])
            {
                cfg.clutter_noise.visible_offset.spawn_prob_per_visible_cone =
                    visible_offset["spawn_prob_per_visible_cone"].as<double>();
            }
            if (visible_offset["ttl_frames_base"])
            {
                cfg.clutter_noise.visible_offset.ttl_frames_base =
                    visible_offset["ttl_frames_base"].as<int>();
            }
            if (visible_offset["ttl_frames_random"])
            {
                cfg.clutter_noise.visible_offset.ttl_frames_random =
                    visible_offset["ttl_frames_random"].as<int>();
            }
            if (visible_offset["delete_prob_after_ttl"])
            {
                cfg.clutter_noise.visible_offset.delete_prob_after_ttl =
                    visible_offset["delete_prob_after_ttl"].as<double>();
            }
            if (visible_offset["offset_distance_min"])
            {
                cfg.clutter_noise.visible_offset.offset_distance_min =
                    visible_offset["offset_distance_min"].as<double>();
            }
            if (visible_offset["offset_distance_max"])
            {
                cfg.clutter_noise.visible_offset.offset_distance_max =
                    visible_offset["offset_distance_max"].as<double>();
            }
        }
    }

    if (root["color"] && root["color"]["mode"])
    {
        cfg.color_mode = root["color"]["mode"].as<std::string>();
    }
    if (root["color"] && root["color"]["partial_noise"])
    {
        const auto partial_noise = root["color"]["partial_noise"];
        if (partial_noise["lock_correct_distance"])
        {
            cfg.partial_noise.lock_correct_distance = partial_noise["lock_correct_distance"].as<double>();
        }
        if (partial_noise["min_wrong_prob"])
        {
            cfg.partial_noise.min_wrong_prob = partial_noise["min_wrong_prob"].as<double>();
        }
        if (partial_noise["max_wrong_prob"])
        {
            cfg.partial_noise.max_wrong_prob = partial_noise["max_wrong_prob"].as<double>();
        }
        if (partial_noise["ttl_frames_base"])
        {
            cfg.partial_noise.ttl_frames_base = partial_noise["ttl_frames_base"].as<int>();
        }
        if (partial_noise["ttl_frames_random"])
        {
            cfg.partial_noise.ttl_frames_random = partial_noise["ttl_frames_random"].as<int>();
        }
    }
    if (root["position_noise"])
    {
        const auto position_noise = root["position_noise"];
        if (position_noise["mode"])
        {
            cfg.position_noise.mode = position_noise["mode"].as<std::string>();
        }
        if (position_noise["seed"])
        {
            cfg.position_noise.seed = position_noise["seed"].as<int64_t>();
        }
        if (position_noise["normal"] && position_noise["normal"]["stddev"])
        {
            const auto stddev = position_noise["normal"]["stddev"];
            if (stddev["x"])
            {
                cfg.position_noise.normal.stddev_x = stddev["x"].as<double>();
            }
            if (stddev["y"])
            {
                cfg.position_noise.normal.stddev_y = stddev["y"].as<double>();
            }
            if (stddev["z"])
            {
                cfg.position_noise.normal.stddev_z = stddev["z"].as<double>();
            }
        }
    }

    config_ = cfg;
    map_processor_.SetConfig(cfg);
    return true;
}

bool LidarOutputPubNode::LoadDelayConfig()
{
    auto config_opt = LoadPackageYaml("has_core", "lidar_output_pub.yaml");
    if (config_opt)
    {
        delay_cfg_ = common::ParseDelayConfig(*config_opt);
    }
    delay_pub_.Configure(delay_cfg_.delay_s(), publish_rate_hz_);
    RCLCPP_INFO(this->get_logger(), "Output delay: %s (%.0f ms).",
        delay_cfg_.delay_s() > 0.0 ? "enabled" : "disabled", delay_cfg_.fixed_ms);
    return true;
}

bool LidarOutputPubNode::ApplyPendingOps()
{
    if (pending_ops_.empty())
    {
        return false;
    }

    bool changed = false;
    for (const auto& op : pending_ops_)
    {
        if (op.type == common::UpdateType::ResetAll)
        {
            cone_table_.clear();
            publish_order_.clear();
            changed = true;
            continue;
        }

        if (op.type == common::UpdateType::Erase)
        {
            const auto it = cone_table_.find(op.id);
            if (it == cone_table_.end())
            {
                continue;
            }

            cone_table_.erase(it);
            publish_order_.erase(
                std::remove(publish_order_.begin(), publish_order_.end(), op.id),
                publish_order_.end());
            changed = true;
            continue;
        }

        auto it = cone_table_.find(op.id);
        if (it == cone_table_.end())
        {
            cone_table_.emplace(op.id, op.cone);
            publish_order_.push_back(op.id);
            changed = true;
            continue;
        }

        // upsert: 覆盖同 id 的当前记录，支持增量修改。
        it->second = op.cone;
        changed = true;
    }

    pending_ops_.clear();
    dirty_ = dirty_ || changed;
    return changed;
}

void LidarOutputPubNode::RefreshHeaderStamp()
{
    cached_output_msg_.header.frame_id = "map";
    if (has_odom_stamp_)
    {
        cached_output_msg_.header.stamp = latest_odom_stamp_;
    }
    else
    {
        cached_output_msg_.header.stamp = this->now();
    }
    cached_output_msg_.global_bounding_box_array.header = cached_output_msg_.header;

    for (auto& box : cached_output_msg_.global_bounding_box_array.boxes)
    {
        box.header = cached_output_msg_.header;
    }
}

void LidarOutputPubNode::RebuildCachedOutput()
{
    cached_output_msg_ = lidar_msgs::msg::LidarOutput{};
    cached_output_msg_.header.frame_id = "map";
    if (has_odom_stamp_)
    {
        cached_output_msg_.header.stamp = latest_odom_stamp_;
    }
    else
    {
        cached_output_msg_.header.stamp = this->now();
    }
    cached_output_msg_.global_bounding_box_array.header = cached_output_msg_.header;
    cached_output_msg_.global_bounding_box_array.boxes.reserve(publish_order_.size());

    for (const uint32_t id : publish_order_)
    {
        const auto it = cone_table_.find(id);
        if (it == cone_table_.end())
        {
            continue;
        }

        const common::ConeRecord& cone = it->second;
        jsk_recognition_msgs::msg::BoundingBox bbox;
        bbox.header = cached_output_msg_.header;
        bbox.pose = common::ToRosPose(cone.pose);
        bbox.dimensions = common::ToRosVector3(cone.size);
        bbox.label = static_cast<uint32_t>(common::LabelOf(cone.color));
        // 按约定：value 填唯一 id（double 表达）。
        bbox.value = static_cast<double>(cone.id);
        cached_output_msg_.global_bounding_box_array.boxes.push_back(bbox);
    }

    dirty_ = false;
}

void LidarOutputPubNode::OnPublishTimer()
{
    lidar_msgs::msg::LidarOutput msg_to_publish;
    tf2::Transform t_world_map;
    tf2::Transform t_world_vehicle;
    rclcpp::Time ref_stamp;
    bool has_tf_ready = false;

    if (!global_map_mode_)
    {
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            has_tf_ready = has_world_to_map_tf_ && has_world_to_vehicle_pose_;
            if (has_tf_ready)
            {
                t_world_map = t_world_map_;
                t_world_vehicle = t_world_vehicle_;
            }
        }

        if (has_tf_ready)
        {
            // 先在锁外执行地图处理，减少锁占用时间。
            map_processor_.ProcessFrame(t_world_map, t_world_vehicle);
            auto frame_ops = map_processor_.TakeGeneratedOps();

            // 再将本帧操作并入主节点的增量队列。
            if (!frame_ops.empty())
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                pending_ops_.insert(
                    pending_ops_.end(),
                    std::make_move_iterator(frame_ops.begin()),
                    std::make_move_iterator(frame_ops.end()));
            }
        }
    }
    // TrackB（定位）跳过增量建图：全局图已在 BuildGlobalMapFromTrack 一次性构建。

    {
        std::lock_guard<std::mutex> lock(state_mutex_);

        // 发布前先应用所有增量修改；若无修改则直接复用缓存。
        ApplyPendingOps();
        if (dirty_)
        {
            RebuildCachedOutput();
        }
        else
        {
            RefreshHeaderStamp();
        }

        msg_to_publish = cached_output_msg_;
        ref_stamp = latest_odom_stamp_;

        // RESET 请求由发布线程消费：丢弃重置前滞留的延迟消息。
        if (delay_clear_requested_)
        {
            delay_pub_.Clear();
            delay_clear_requested_ = false;
        }
    }

    // 输出延迟：release 以 odom 的 sim 戳为基准（消息戳 = odom 戳，不改写）；
    // 放行参考钟用节点时钟（use_sim_time 下即 sim 时间，暂停时定时器/时钟同步冻结）。
    const rclcpp::Time release_stamp =
        ref_stamp + rclcpp::Duration::from_seconds(delay_cfg_.delay_s());
    delay_pub_.Push(msg_to_publish, release_stamp);
    if (const auto* due = delay_pub_.GetDue(this->now()))
    {
        lidar_output_pub_->publish(*due);
    }
}

} // namespace has
