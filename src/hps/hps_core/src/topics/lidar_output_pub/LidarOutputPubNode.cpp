#include "hps_core/topics/lidar_output_pub/LidarOutputPubNode.h"
#include "hps_core/common/TrackProvider.hpp"
#include "hps_core/common/MapTypesRos.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <functional>
#include <iterator>
#include <string>

#include <jsk_recognition_msgs/msg/bounding_box.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <yaml-cpp/yaml.h>

namespace hps
{
namespace
{

std::string NormalizePublishMode(const std::string& publish_mode_raw)
{
    std::string mode = publish_mode_raw;
    for (char& ch : mode)
    {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    if (mode == "timer")
    {
        return "Timer";
    }
    return "";
}

} // namespace

LidarOutputPubNode::LidarOutputPubNode() : common::ManagedNode("lidar_output_pub_node")
{
    RCLCPP_DEBUG(this->get_logger(), "LidarOutputPubNode has been started.");
    t_world_map_.setIdentity();
    t_world_vehicle_.setIdentity();

    this->declare_parameter<int>("publish_rate", 10);
    this->declare_parameter<std::string>("publish_mode", "Timer");
    publish_rate_hz_ = this->get_parameter("publish_rate").as_int();
    publish_mode_ = NormalizePublishMode(this->get_parameter("publish_mode").as_string());

    if (publish_rate_hz_ <= 0)
    {
        RCLCPP_WARN(this->get_logger(), "Invalid publish_rate=%d, fallback to 10 Hz.", publish_rate_hz_);
        publish_rate_hz_ = 10;
    }
    if (publish_mode_.empty())
    {
        RCLCPP_WARN(this->get_logger(), "publish_mode is not Timer for /lidar_output, fallback to Timer.");
        publish_mode_ = "Timer";
    }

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

    lidar_output_pub_ = this->create_publisher<lidar_msgs::msg::LidarOutput>("/lidar_output", 10);
    publish_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(1000 / publish_rate_hz_),
        std::bind(&LidarOutputPubNode::OnPublishTimer, this));

    if (!LoadInitialMapFromJson())
    {
        RCLCPP_WARN(this->get_logger(), "Failed to load initial map json, publishing empty /lidar_output.");
    }
    if (!LoadProcessorConfig())
    {
        RCLCPP_WARN(this->get_logger(), "Failed to load lidar_output_pub.yaml config, using defaults.");
    }

    RCLCPP_INFO(this->get_logger(),
        "Using publish_mode=%s, publish_rate=%d Hz.",
        publish_mode_.c_str(), publish_rate_hz_);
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

    // 仅将整图传入 Processor；主存储由 Processor 每帧产生的 UpdateOp 驱动。
    map_processor_.SetMapData(store.GetCones(common::Frame::World));

    RCLCPP_INFO(this->get_logger(), "Loaded %zu cones into memory from json.", store.GetCones(common::Frame::World).size());
    return true;
}

bool LidarOutputPubNode::LoadProcessorConfig()
{
    const std::string package_share = ament_index_cpp::get_package_share_directory("hps_core");
    const std::string config_path = package_share + "/config/lidar_output_pub.yaml";

    YAML::Node root;
    try
    {
        root = YAML::LoadFile(config_path);
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to load config %s: %s", config_path.c_str(), e.what());
        return false;
    }

    if (!root["lidar"] || !root["lidar"]["mount"])
    {
        RCLCPP_ERROR(this->get_logger(), "Config missing key: lidar.mount");
        return false;
    }

    const auto lidar = root["lidar"];
    const auto mount = lidar["mount"];

    lidar_output_pub::LidarOutputMapProcessor::Config cfg;
    cfg.mount.x = mount["x"].as<double>();
    cfg.mount.y = mount["y"].as<double>();
    cfg.mount.z = mount["z"].as<double>();
    cfg.mount.yaw = mount["yaw"].as<double>();
    cfg.range_min = lidar["range_min"].as<double>();
    cfg.range_max = lidar["range_max"].as<double>();
    cfg.fov_deg = lidar["fov_deg"].as<double>();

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

    map_processor_.SetConfig(cfg);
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
    bool has_tf_ready = false;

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
    }

    // 按当前约定，仅填 header 与 global_bounding_box_array。
    lidar_output_pub_->publish(msg_to_publish);
}

} // namespace hps
