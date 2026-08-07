#include "hps_core/topics/sense_cone_bbox_pub/SenseConeBBoxPubNode.h"
#include "hps_core/common/TrackProvider.hpp"
#include "hps_core/common/MapTypesRos.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <functional>
#include <iterator>
#include <string>

#include <tf2/LinearMath/Quaternion.h>
#include <jsk_recognition_msgs/msg/bounding_box.hpp>
#include <yaml-cpp/yaml.h>

namespace hps
{
namespace
{

std::string NormalizeTimestampSource(const std::string& timestamp_source_raw)
{
    std::string source = timestamp_source_raw;
    for (char& ch : source)
    {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }

    if (source == "system" || source == "system_time" || source == "wall" || source == "wall_time")
    {
        return "System";
    }
    if (source == "lidar" || source == "lidar_time" || source == "sensor")
    {
        return "Lidar";
    }
    return "";
}

} // namespace

SenseConeBBoxPubNode::SenseConeBBoxPubNode()
: common::ManagedNode("sense_cone_bbox_pub_node")
{
    RCLCPP_DEBUG(this->get_logger(), "SenseConeBBoxPubNode has been started.");

    t_world_map_.setIdentity();
    t_world_vehicle_.setIdentity();

    // 统一按 publish_rate 定时发布
    this->declare_parameter<int>("publish_rate", 10);
    this->declare_parameter<std::string>("topic_name", topic_name_);
    publish_rate_hz_ = this->get_parameter("publish_rate").as_int();
    topic_name_ = this->get_parameter("topic_name").as_string();

    if (publish_rate_hz_ <= 0)
    {
        RCLCPP_WARN(this->get_logger(), "Invalid publish_rate=%d, fallback to 10 Hz.", publish_rate_hz_);
        publish_rate_hz_ = 10;
    }

    // 订阅仿真激光雷达点云，仅在时间戳来源配置为 lidar 时用于对齐 /sense_cone_bbox 时间戳语义。
    lidar_points_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/sim/lidar/points", 10,
        std::bind(&SenseConeBBoxPubNode::OnLidarPoints, this, std::placeholders::_1));

    auto tf_static_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    tf_static_sub_ = this->create_subscription<tf2_msgs::msg::TFMessage>(
        "/tf_static", tf_static_qos,
        std::bind(&SenseConeBBoxPubNode::OnTfStatic, this, std::placeholders::_1));

    sim_odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/sim/odom", 10,
        std::bind(&SenseConeBBoxPubNode::OnSimOdom, this, std::placeholders::_1));

    sense_cone_bbox_pub_ = this->create_publisher<jsk_recognition_msgs::msg::BoundingBoxArray>(
        topic_name_, rclcpp::QoS(10).best_effort());
    publish_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(1000 / publish_rate_hz_),
        std::bind(&SenseConeBBoxPubNode::OnPublishTimer, this));

    if (!LoadInitialMapFromJson())
    {
        RCLCPP_WARN(this->get_logger(), "Failed to load track cones, node will publish empty detections.");
    }
    if (!LoadProcessorConfig())
    {
        RCLCPP_WARN(this->get_logger(), "Failed to load sense_cone_bbox_pub config, using defaults.");
    }
    LoadDelayConfig(); // 读取输出延迟配置（sense_cone_bbox_pub.yaml 的 delay 段）

    RCLCPP_INFO(this->get_logger(),
        "Publishing %s at %d Hz, timestamp_source=%s.",
        topic_name_.c_str(), publish_rate_hz_, timestamp_source_.c_str());
}

bool SenseConeBBoxPubNode::LoadInitialMapFromJson()
{
    common::TrackProvider store;
    const auto [ok, err] = store.Load();
    if (!ok)
    {
        RCLCPP_ERROR(this->get_logger(), "Load map json failed: %s", err.c_str());
        return false;
    }

    map_processor_.SetMapData(store.GetCones(common::Frame::World));

    RCLCPP_INFO(this->get_logger(), "Loaded %zu cones into memory from json.", store.GetCones(common::Frame::World).size());
    return true;
}

bool SenseConeBBoxPubNode::LoadProcessorConfig()
{
    auto config_opt = LoadPackageYaml("hps_core", "sense_cone_bbox_pub.yaml");
    if (!config_opt)
    {
        return false;
    }
    const YAML::Node root = *config_opt;

    if (!root["lidar"])
    {
        RCLCPP_ERROR(this->get_logger(), "lidar config missing key: lidar");
        return false;
    }

    const auto lidar = root["lidar"];

    // 雷达挂载唯一真源：racecar.yaml sensors.lidar（相对 base_link/CG），
    // 与 xacro / TFPubNode 同源，禁止在本地 yaml 保留副本。
    auto mount_opt = LoadPackageYaml("hps_description", "racecar.yaml");
    if (!mount_opt || !(*mount_opt)["sensors"] || !(*mount_opt)["sensors"]["lidar"])
    {
        RCLCPP_ERROR(this->get_logger(), "racecar.yaml missing sensors.lidar (vehicle mount source).");
        return false;
    }
    const auto mount = (*mount_opt)["sensors"]["lidar"];

    sense_cone_bbox_pub::SenseConeBBoxMapProcessor::Config cfg;
    cfg.mount.x = mount["x"].as<double>();
    cfg.mount.y = mount["y"].as<double>();
    cfg.mount.z = mount["z"].as<double>();
    cfg.mount.yaw = mount["yaw"].as<double>();
    cfg.range_min = lidar["range_min"].as<double>();
    cfg.range_max = lidar["range_max"].as<double>();
    cfg.fov_deg = lidar["fov_deg"].as<double>();

    if (!root["bbox"] || !root["bbox"]["size"])
    {
        RCLCPP_ERROR(this->get_logger(), "sense_cone_bbox_pub config missing key: bbox.size");
        return false;
    }

    const auto bbox_size = root["bbox"]["size"];
    cfg.bbox_size.x = bbox_size["x"].as<double>();
    cfg.bbox_size.y = bbox_size["y"].as<double>();
    cfg.bbox_size.z = bbox_size["z"].as<double>();

    if (root["noise"])
    {
        const auto noise = root["noise"];
        if (noise["mode"])
        {
            std::string mode = noise["mode"].as<std::string>();
            for (char& ch : mode)
            {
                ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
            }
            cfg.position_noise.mode = mode;
        }
        if (noise["stddev"])
        {
            const auto stddev = noise["stddev"];
            if (stddev["x"])
            {
                cfg.position_noise.stddev_x = std::max(0.0, stddev["x"].as<double>());
            }
            if (stddev["y"])
            {
                cfg.position_noise.stddev_y = std::max(0.0, stddev["y"].as<double>());
            }
            if (stddev["z"])
            {
                cfg.position_noise.stddev_z = std::max(0.0, stddev["z"].as<double>());
            }
        }
        if (noise["seed"])
        {
            cfg.position_noise.seed = noise["seed"].as<int64_t>();
        }
    }

    const std::string timestamp_source_raw = root["publish"] && root["publish"]["timestamp_source"]
        ? root["publish"]["timestamp_source"].as<std::string>()
        : "system";
    timestamp_source_ = NormalizeTimestampSource(timestamp_source_raw);
    if (timestamp_source_.empty())
    {
        RCLCPP_WARN(this->get_logger(),
            "Invalid publish.timestamp_source=%s in sense_cone_bbox_pub.yaml, fallback to System.",
            timestamp_source_raw.c_str());
        timestamp_source_ = "System";
    }

    map_processor_.SetConfig(cfg);
    return true;
}

bool SenseConeBBoxPubNode::LoadDelayConfig()
{
    auto config_opt = LoadPackageYaml("hps_core", "sense_cone_bbox_pub.yaml");
    if (config_opt)
    {
        delay_cfg_ = common::ParseDelayConfig(*config_opt);
    }
    delay_pub_.Configure(delay_cfg_.delay_s(), publish_rate_hz_);
    RCLCPP_INFO(this->get_logger(), "Output delay: %s (%.0f ms).",
        delay_cfg_.delay_s() > 0.0 ? "enabled" : "disabled", delay_cfg_.fixed_ms);
    // delay 启用时输出时间戳强制使用 /sim/odom 的 sim 戳，否则年龄混用两个时钟不可测。
    if (delay_cfg_.delay_s() > 0.0 && timestamp_source_ != "Lidar")
    {
        RCLCPP_WARN(this->get_logger(),
            "delay enabled: header.stamp forced to /sim/odom sim time "
            "(overriding publish.timestamp_source=%s).", timestamp_source_.c_str());
    }
    return true;
}

std::string SenseConeBBoxPubNode::ResolveClassIdFromLabel(int label)
{
    if (label == 0)
    {
        return "0";
    }
    if (label == 1)
    {
        return "1";
    }
    if (label == 2)
    {
        return "2";
    }
    return "100";
}

void SenseConeBBoxPubNode::OnLidarPoints(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    latest_lidar_stamp_ = msg->header.stamp;
    has_lidar_stamp_ = true;
}

void SenseConeBBoxPubNode::OnTfStatic(const tf2_msgs::msg::TFMessage::SharedPtr msg)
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

void SenseConeBBoxPubNode::OnSimOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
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

bool SenseConeBBoxPubNode::ApplyPendingOps()
{
    if (pending_ops_.empty())
    {
        return false;
    }

    bool changed = false;
    for (const auto& op : pending_ops_)
    {
        if (op.type == sense_cone_bbox_pub::UpdateType::ResetAll)
        {
            detection_table_.clear();
            publish_order_.clear();
            changed = true;
            continue;
        }

        if (op.type == sense_cone_bbox_pub::UpdateType::Erase)
        {
            const auto it = detection_table_.find(op.id);
            if (it == detection_table_.end())
            {
                continue;
            }

            detection_table_.erase(it);
            publish_order_.erase(
                std::remove(publish_order_.begin(), publish_order_.end(), op.id),
                publish_order_.end());
            changed = true;
            continue;
        }

        auto it = detection_table_.find(op.id);
        if (it == detection_table_.end())
        {
            detection_table_.emplace(op.id, op.detection);
            publish_order_.push_back(op.id);
            changed = true;
            continue;
        }

        // upsert: 覆盖同 id 的当前记录，支持噪声或检测结果按帧更新。
        it->second = op.detection;
        changed = true;
    }

    pending_ops_.clear();
    dirty_ = dirty_ || changed;
    return changed;
}

void SenseConeBBoxPubNode::RefreshHeaderStamp(const rclcpp::Time& stamp)
{
    cached_output_msg_.header.frame_id = "map";
    cached_output_msg_.header.stamp = stamp;

    for (auto& box : cached_output_msg_.boxes)
    {
        box.header = cached_output_msg_.header;
    }
}

void SenseConeBBoxPubNode::RebuildCachedOutput(const rclcpp::Time& stamp)
{
    cached_output_msg_ = jsk_recognition_msgs::msg::BoundingBoxArray{};
    cached_output_msg_.header.frame_id = "map";
    cached_output_msg_.header.stamp = stamp;
    cached_output_msg_.boxes.reserve(publish_order_.size());

    for (const uint32_t id : publish_order_)
    {
        const auto it = detection_table_.find(id);
        if (it == detection_table_.end())
        {
            continue;
        }

        const sense_cone_bbox_pub::DetectionRecord& record = it->second;
        jsk_recognition_msgs::msg::BoundingBox box;
        box.header = cached_output_msg_.header;
        box.pose = common::ToRosPose(record.cone.pose);
        box.dimensions = common::ToRosVector3(record.cone.size);
        box.label = static_cast<uint32_t>(common::LabelOf(record.cone.color));
        box.value = static_cast<float>(record.cone.id);
        cached_output_msg_.boxes.push_back(box);
    }

    dirty_ = false;
}

void SenseConeBBoxPubNode::OnPublishTimer()
{
    jsk_recognition_msgs::msg::BoundingBoxArray msg_to_publish;
    tf2::Transform t_world_map;
    tf2::Transform t_world_vehicle;
    rclcpp::Time output_stamp;
    bool has_tf_ready = false;
    const bool delay_enabled = delay_cfg_.delay_s() > 0.0;
    const bool use_lidar_timestamp = !delay_enabled && (timestamp_source_ == "Lidar");

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        has_tf_ready = has_world_to_map_tf_ && has_world_to_vehicle_pose_;
        if (!has_tf_ready)
        {
            return;
        }
        if (use_lidar_timestamp && !has_lidar_stamp_)
        {
            return;
        }
        if (delay_enabled && !has_odom_stamp_)
        {
            return;
        }

        t_world_map = t_world_map_;
        t_world_vehicle = t_world_vehicle_;
        if (delay_enabled)
        {
            // 延迟语义要求 sim 源戳：delay>0 时强制用 odom 的 sim 时间戳。
            output_stamp = latest_odom_stamp_;
        }
        else if (use_lidar_timestamp)
        {
            output_stamp = latest_lidar_stamp_;
        }
    }

    if (!use_lidar_timestamp && !delay_enabled)
    {
        output_stamp = rclcpp::Clock(RCL_SYSTEM_TIME).now();
    }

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

    {
        std::lock_guard<std::mutex> lock(state_mutex_);

        // 发布前先应用所有增量修改；若无修改则直接复用缓存。
        ApplyPendingOps();
        if (dirty_)
        {
            RebuildCachedOutput(output_stamp);
        }
        else
        {
            RefreshHeaderStamp(output_stamp);
        }

        msg_to_publish = cached_output_msg_;
    }

    // 输出延迟：以输出时间戳为参考（sim 源），push 后发布到期帧。
    const rclcpp::Time ref_stamp(output_stamp);
    const rclcpp::Time release_stamp =
        ref_stamp + rclcpp::Duration::from_seconds(delay_cfg_.delay_s());
    delay_pub_.Push(msg_to_publish, release_stamp);
    if (const auto* due = delay_pub_.GetDue(ref_stamp))
    {
        sense_cone_bbox_pub_->publish(*due);
    }
}

} // namespace hps
