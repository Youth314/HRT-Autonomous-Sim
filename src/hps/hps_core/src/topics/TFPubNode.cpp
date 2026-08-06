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
    if (loadTFConfig()) {
        LoadLidarMount();   // 加载雷达挂载（racecar.yaml sensors.lidar），失败仅告警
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
    tf_configs_ = *config_opt;

    // 验证顶级是数组
    if (!tf_configs_.IsSequence()) {
        RCLCPP_ERROR(this->get_logger(), "TF config must be a YAML sequence (array)");
        return false;
    }

    if (tf_configs_.size() == 0) {
        RCLCPP_ERROR(this->get_logger(), "TF config array is empty");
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

    RCLCPP_INFO(this->get_logger(), "Loaded %zu TF configurations", tf_configs_.size());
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

bool TFPubNode::appendWorldToMapFromLaunch(tf2_msgs::msg::TFMessage& tf_msg)
{
    try {
        // world<-map 变换由 TrackProvider 统一提供（start_pose 优先级见 common/README.md）。
        common::TrackProvider track_provider;
        const auto [ok, error] = track_provider.Load();
        if (!ok) {
            RCLCPP_WARN(this->get_logger(), "Failed to load track data (%s), skip world->map static TF", error.c_str());
            return false;
        }

        const common::Transform t = track_provider.GetTransform(common::Frame::Map, common::Frame::World);

        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp = rclcpp::Time(0);
        transform.header.frame_id = "world";
        transform.child_frame_id = "map";
        transform.transform.translation.x = t.translation.x;
        transform.transform.translation.y = t.translation.y;
        transform.transform.translation.z = t.translation.z;
        transform.transform.rotation.x = t.rotation.x;
        transform.transform.rotation.y = t.rotation.y;
        transform.transform.rotation.z = t.rotation.z;
        transform.transform.rotation.w = t.rotation.w;

        tf_msg.transforms.push_back(transform);
        RCLCPP_INFO(this->get_logger(), "Prepared static TF 'start_pose_world_map': world -> map");
        return true;
    } catch (const YAML::Exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Failed to parse launch.yaml from HPS_CONFIG_DIR: %s", e.what());
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Failed to append world->map static TF: %s", e.what());
    }

    return false;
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

    try {
        // /sim/odom 提供的是 world 坐标系下的车辆 CG 位姿（模型原点 = base_link）。
        // 这里直接作为 map->base_link 发布；world<->map 的偏移关系在
        // docs/design/coordinate-system.md 的全局部分标注，待后续深审。
        const auto& pose = latest_odom_msg_->pose.pose;

        // 发布 map -> base_link 变换
        geometry_msgs::msg::TransformStamped transform_map_to_base_link;
        transform_map_to_base_link.header.stamp = this->get_clock()->now();
        transform_map_to_base_link.header.frame_id = "map";
        transform_map_to_base_link.child_frame_id = "base_link";

        transform_map_to_base_link.transform.translation.x = pose.position.x;
        transform_map_to_base_link.transform.translation.y = pose.position.y;
        transform_map_to_base_link.transform.translation.z = pose.position.z;
        transform_map_to_base_link.transform.rotation = pose.orientation;

        tf_msg.transforms.push_back(transform_map_to_base_link);

        RCLCPP_DEBUG(this->get_logger(), "Published dynamic TF 'map_to_base_link': map -> base_link");
        return true;

    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Error appending map->base_link dynamic TF from /sim/odom: %s", e.what());
    }

    return false;
}

} // namespace hps
