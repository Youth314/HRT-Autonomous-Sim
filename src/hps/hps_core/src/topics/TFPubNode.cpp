#include "hps_core/topics/TFPubNode.h"
#include "hps_core/common/TrackProvider.hpp"
#include <chrono>
#include <cstdlib>
#include <memory>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>

namespace hps {

TFPubNode::TFPubNode() : common::ManagedNode("tf_pub_node")
{
    RCLCPP_DEBUG(this->get_logger(), "TFPubNode has been started.");

    // /tf: 动态 TF，常规 volatile QoS
    auto tf_qos = rclcpp::QoS(rclcpp::KeepLast(100)).reliable().durability_volatile();
    tf_pub_ = this->create_publisher<tf2_msgs::msg::TFMessage>("/tf", tf_qos);

    // /tf_static: 静态 TF，必须使用 transient_local 才能被 TF2/RViz 正常接收
    auto tf_static_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    tf_static_pub_ = this->create_publisher<tf2_msgs::msg::TFMessage>("/tf_static", tf_static_qos);

    // 订阅 /sim/odom 话题，获取车辆位姿用于计算 map->lidar 变换
    odom_subscription_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/sim/odom", 10,
        std::bind(&TFPubNode::onOdom, this, std::placeholders::_1));

    // 加载配置并发布（LoadPackageYaml 内部已处理定位/解析异常）
    // （timestamp_source 由 loadTFConfig 从 tf.yaml 读取）
    if (loadTFConfig()) {
        LoadLidarMount();   // 加载雷达挂载（racecar.yaml sensors.lidar），失败仅告警
        LoadWorldToMap();   // 加载 world<->map 变换（TrackProvider），失败仅告警
        publishTFStatic();
        publishTF();
        publish_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(10),
            std::bind(&TFPubNode::onTimer, this));
    }
}

TFPubNode::~TFPubNode() {}

bool TFPubNode::loadTFConfig()
{
    auto config_opt = LoadPackageYaml("hps_core", "tf.yaml");
    if (!config_opt) {
        return false;
    }
    const YAML::Node root = *config_opt;

    if (root.IsMap()) {
        // 新格式：顶层 map {timestamp_source, transforms: [...]}
        if (root["timestamp_source"]) {
            timestamp_source_ = root["timestamp_source"].as<std::string>();
        }
        if (timestamp_source_ != "sim" && timestamp_source_ != "system") {
            RCLCPP_WARN(this->get_logger(),
                "Invalid timestamp_source '%s', fallback to 'sim'.", timestamp_source_.c_str());
            timestamp_source_ = "sim";
        }
        const YAML::Node transforms = root["transforms"];
        if (!transforms || !transforms.IsSequence() || transforms.size() == 0) {
            RCLCPP_ERROR(this->get_logger(), "tf.yaml missing transforms sequence");
            return false;
        }
        tf_configs_ = transforms;
    }
    else if (root.IsSequence()) {
        // 旧格式兼容：顶层序列直接作为 transforms，timestamp_source 用默认
        RCLCPP_WARN(this->get_logger(),
            "tf.yaml old format (top-level sequence), timestamp_source defaults to 'sim'.");
        tf_configs_ = root;
    }
    else {
        RCLCPP_ERROR(this->get_logger(), "tf.yaml must be a YAML map or sequence");
        return false;
    }

    if (tf_configs_.size() == 0) {
        RCLCPP_ERROR(this->get_logger(), "tf.yaml transforms is empty");
        return false;
    }

    // 验证每个配置项都有必要字段
    for (size_t i = 0; i < tf_configs_.size(); ++i) {
        const auto& item = tf_configs_[i];
        if (!item["frame_id"] || !item["child_frame_id"] || !item["transform"]) {
            RCLCPP_ERROR(this->get_logger(), "Transform[%zu] missing required fields", i);
            return false;
        }
    }

    RCLCPP_INFO(this->get_logger(), "Loaded %zu TF configurations, timestamp_source=%s",
        tf_configs_.size(), timestamp_source_.c_str());
    return true;
}

void TFPubNode::publishTF()
{
    try {
        auto tf_msg = std::make_shared<tf2_msgs::msg::TFMessage>();

        for (const auto& item : tf_configs_) {
            // 检查 type 字段，默认为 "dynamic"
            std::string tf_type = "dynamic";
            if (item["type"]) {
                tf_type = item["type"].as<std::string>();
            }
            
            // 只发布非 static 的 transform
            if (tf_type != "static") {
                appendTransform(item, *tf_msg, false);
            }
        }

        // 添加 map->base_link 变换（从 /sim/odom 获取，即车辆 CG 位姿）
        appendMapToBaseLinkFromOdom(*tf_msg);

        if (!tf_msg->transforms.empty()) {
            tf_pub_->publish(*tf_msg);
        }
        
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Error publishing dynamic TF: %s", e.what());
    }
}

void TFPubNode::publishTFStatic()
{
    if (static_published_) {
        return;
    }

    try {
        auto tf_msg = std::make_shared<tf2_msgs::msg::TFMessage>();

        for (const auto& item : tf_configs_) {
            // 检查 type 字段
            std::string tf_type = "dynamic";
            if (item["type"]) {
                tf_type = item["type"].as<std::string>();
            }
            
            // 只发布 static 类型的 transform
            if (tf_type == "static") {
                appendTransform(item, *tf_msg, true);
            }
        }

        appendWorldToMapFromLaunch(*tf_msg);
        AppendBaseLinkToLidar(*tf_msg);

        if (!tf_msg->transforms.empty()) {
            tf_static_pub_->publish(*tf_msg);
            static_published_ = true;
        }
        
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Error publishing static TF: %s", e.what());
    }
}

void TFPubNode::onTimer()
{
    publishTF();
}

void TFPubNode::appendTransform(const YAML::Node& transform_config, tf2_msgs::msg::TFMessage& tf_msg, bool is_static)
{
    try {
        // 获取 transform 名称用于日志记录
        std::string tf_name = "unknown";
        if (transform_config["name"]) {
            tf_name = transform_config["name"].as<std::string>();
        }
        
        // 获取时间戳或零时间戳（对于静态 TF）
        auto now = this->get_clock()->now();
        if (is_static) {
            // 静态 TF 通常使用零时间戳
            now = rclcpp::Time(0);
        }
        
        // 获取数据
        std::string frame_id = transform_config["frame_id"].as<std::string>();
        std::string child_frame_id = transform_config["child_frame_id"].as<std::string>();
        
        auto translation = transform_config["transform"]["translation"];
        auto rotation = transform_config["transform"]["rotation"];
        
        // 构建 TransformStamped
        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp = now;
        transform.header.frame_id = frame_id;
        transform.child_frame_id = child_frame_id;
        
        // 设置平移
        transform.transform.translation.x = translation["x"].as<double>();
        transform.transform.translation.y = translation["y"].as<double>();
        transform.transform.translation.z = translation["z"].as<double>();
        
        // 设置旋转（四元数）
        transform.transform.rotation.x = rotation["x"].as<double>();
        transform.transform.rotation.y = rotation["y"].as<double>();
        transform.transform.rotation.z = rotation["z"].as<double>();
        transform.transform.rotation.w = rotation["w"].as<double>();
        
        tf_msg.transforms.push_back(transform);

        if (is_static) {
            RCLCPP_INFO(this->get_logger(), "Prepared static TF '%s': %s -> %s",
                tf_name.c_str(), frame_id.c_str(), child_frame_id.c_str());
        } else {
            RCLCPP_DEBUG(this->get_logger(), "Prepared dynamic TF '%s': %s -> %s",
                tf_name.c_str(), frame_id.c_str(), child_frame_id.c_str());
        }
        
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Error publishing single transform: %s", e.what());
    }
}

bool TFPubNode::LoadWorldToMap()
{
    // world<-map 变换统一经 TrackProvider 提供（start_pose 优先级见 common/README.md；
    // map 原点 = INS(base_link/CG) 发车时刻，方向 x 右 / y 前 / z 上）。
    common::TrackProvider track_provider;
    const auto [ok, error] = track_provider.Load();
    if (!ok) {
        RCLCPP_WARN(this->get_logger(), "Failed to load track data (%s), world->map TF disabled.", error.c_str());
        return false;
    }

    const common::Transform t = track_provider.GetTransform(common::Frame::Map, common::Frame::World);
    world_to_map_ = tf2::Transform(
        tf2::Quaternion(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w),
        tf2::Vector3(t.translation.x, t.translation.y, t.translation.z));
    has_world_to_map_ = true;

    RCLCPP_INFO(this->get_logger(),
        "Prepared world<-map transform: x=%.3f, y=%.3f, z=%.3f.",
        t.translation.x, t.translation.y, t.translation.z);
    return true;
}

bool TFPubNode::appendWorldToMapFromLaunch(tf2_msgs::msg::TFMessage& tf_msg)
{
    if (!has_world_to_map_ && !LoadWorldToMap()) {
        return false;
    }

    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = rclcpp::Time(0);
    transform.header.frame_id = "world";
    transform.child_frame_id = "map";
    transform.transform.translation.x = world_to_map_.getOrigin().x();
    transform.transform.translation.y = world_to_map_.getOrigin().y();
    transform.transform.translation.z = world_to_map_.getOrigin().z();
    const tf2::Quaternion& q = world_to_map_.getRotation();
    transform.transform.rotation.x = q.x();
    transform.transform.rotation.y = q.y();
    transform.transform.rotation.z = q.z();
    transform.transform.rotation.w = q.w();

    tf_msg.transforms.push_back(transform);
    RCLCPP_INFO(this->get_logger(), "Prepared static TF 'start_pose_world_map': world -> map");
    return true;
}

void TFPubNode::onOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(odom_mutex_);
    latest_odom_msg_ = msg;
    has_odom_data_ = true;
}

bool TFPubNode::LoadLidarMount()
{
    // 雷达挂载唯一真源：racecar.yaml 的 sensors.lidar（相对 base_link/CG）。
    auto config_opt = LoadPackageYaml("hps_description", "racecar.yaml");
    if (!config_opt) {
        RCLCPP_WARN(this->get_logger(),
            "Failed to load racecar.yaml, base_link->lidar static TF disabled.");
        return false;
    }
    const YAML::Node sensors = (*config_opt)["sensors"];
    const YAML::Node lidar = sensors ? sensors["lidar"] : YAML::Node();
    if (!lidar) {
        RCLCPP_WARN(this->get_logger(),
            "racecar.yaml missing sensors.lidar, base_link->lidar static TF disabled.");
        return false;
    }
    try {
        lidar_mount_.x = lidar["x"].as<double>();
        lidar_mount_.y = lidar["y"].as<double>();
        lidar_mount_.z = lidar["z"].as<double>();
        lidar_mount_.roll = lidar["roll"].as<double>();
        lidar_mount_.pitch = lidar["pitch"].as<double>();
        lidar_mount_.yaw = lidar["yaw"].as<double>();
    } catch (const std::exception& e) {
        RCLCPP_WARN(this->get_logger(), "Failed to parse sensors.lidar: %s", e.what());
        return false;
    }
    lidar_mount_loaded_ = true;
    return true;
}

bool TFPubNode::AppendBaseLinkToLidar(tf2_msgs::msg::TFMessage& tf_msg)
{
    if (!lidar_mount_loaded_) {
        return false;
    }
    try {
        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp = rclcpp::Time(0);
        transform.header.frame_id = "base_link";
        transform.child_frame_id = "lidar";
        transform.transform.translation.x = lidar_mount_.x;
        transform.transform.translation.y = lidar_mount_.y;
        transform.transform.translation.z = lidar_mount_.z;
        tf2::Quaternion q;
        q.setRPY(lidar_mount_.roll, lidar_mount_.pitch, lidar_mount_.yaw);
        transform.transform.rotation.x = q.x();
        transform.transform.rotation.y = q.y();
        transform.transform.rotation.z = q.z();
        transform.transform.rotation.w = q.w();

        tf_msg.transforms.push_back(transform);
        RCLCPP_INFO(this->get_logger(), "Prepared static TF 'base_link_lidar': base_link -> lidar");
        return true;
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Error appending base_link->lidar static TF: %s", e.what());
    }
    return false;
}

bool TFPubNode::appendMapToBaseLinkFromOdom(tf2_msgs::msg::TFMessage& tf_msg)
{
    std::lock_guard<std::mutex> lock(odom_mutex_);

    if (!has_odom_data_ || !latest_odom_msg_) {
        RCLCPP_DEBUG(this->get_logger(), "No /sim/odom data available yet, skip map->base_link dynamic TF");
        return false;
    }
    if (!has_world_to_map_ && !LoadWorldToMap()) {
        RCLCPP_WARN(this->get_logger(), "world->map transform unavailable, skip map->base_link dynamic TF");
        return false;
    }

    try {
        // /sim/odom 提供 world 系车辆 CG 位姿（模型原点 = base_link = INS）。
        // map 原点 = INS 发车时刻，故 map 系位姿 = Inverse(world_to_map_) * world 位姿
        // （与 CurrentPosePubNode / PlanningSimulatorNode 的 world->map 换算一致）。
        const auto& pose = latest_odom_msg_->pose.pose;
        const tf2::Transform t_world_base(
            tf2::Quaternion(pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w),
            tf2::Vector3(pose.position.x, pose.position.y, pose.position.z));
        const tf2::Transform t_map_base = world_to_map_.inverse() * t_world_base;

        // 发布 map -> base_link 变换
        geometry_msgs::msg::TransformStamped transform_map_to_base_link;
        // 时间戳来源由 timestamp_source 参数控制：
        //   sim    —— 用 odom 的 sim 时间戳，与点云/odom 同源（foxglove 可精确匹配）
        //   system —— 用墙钟（旧行为，会与 sim 时间的点云不同源导致显示错位）
        if (timestamp_source_ == "sim")
            transform_map_to_base_link.header.stamp = latest_odom_msg_->header.stamp;
        else
            transform_map_to_base_link.header.stamp = this->get_clock()->now();
        transform_map_to_base_link.header.frame_id = "map";
        transform_map_to_base_link.child_frame_id = "base_link";

        const tf2::Vector3& origin = t_map_base.getOrigin();
        transform_map_to_base_link.transform.translation.x = origin.x();
        transform_map_to_base_link.transform.translation.y = origin.y();
        transform_map_to_base_link.transform.translation.z = origin.z();
        const tf2::Quaternion& rot = t_map_base.getRotation();
        transform_map_to_base_link.transform.rotation.x = rot.x();
        transform_map_to_base_link.transform.rotation.y = rot.y();
        transform_map_to_base_link.transform.rotation.z = rot.z();
        transform_map_to_base_link.transform.rotation.w = rot.w();

        tf_msg.transforms.push_back(transform_map_to_base_link);

        RCLCPP_DEBUG(this->get_logger(), "Published dynamic TF 'map_to_base_link': map -> base_link");
        return true;

    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Error appending map->base_link dynamic TF from /sim/odom: %s", e.what());
    }

    return false;
}

} // namespace hps
