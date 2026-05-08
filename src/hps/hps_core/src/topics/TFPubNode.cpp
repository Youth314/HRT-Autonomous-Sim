#include "hps_core/topics/TFPubNode.h"
#include <chrono>
#include <cstdlib>
#include <memory>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <tf2/LinearMath/Quaternion.h>

namespace hps {

TFPubNode::TFPubNode() : rclcpp::Node("tf_pub_node")
{
    RCLCPP_INFO(this->get_logger(), "TFPubNode has been started.");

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

    // 获取 tf.yaml 配置文件路径
    try {
        std::string package_share_dir = ament_index_cpp::get_package_share_directory("hps_core");
        tf_config_path_ = package_share_dir + "/config/tf.yaml";
        RCLCPP_INFO(this->get_logger(), "TF config path: %s", tf_config_path_.c_str());
        
        // 加载配置并发布
        if (loadTFConfig(tf_config_path_)) {
            publishTFStatic();
            publishTF();
            publish_timer_ = this->create_wall_timer(
                std::chrono::milliseconds(10),
                std::bind(&TFPubNode::onTimer, this));
        }
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Failed to load TF config: %s", e.what());
    }
}

TFPubNode::~TFPubNode() {}

bool TFPubNode::loadTFConfig(const std::string& config_path)
{
    try {
        tf_configs_ = YAML::LoadFile(config_path);
        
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
        
    } catch (const YAML::Exception& e) {
        RCLCPP_ERROR(this->get_logger(), "YAML parsing error: %s", e.what());
        return false;
    }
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

        // 添加 map->lidar 变换（从 /sim/odom 获取）
        appendMapToLidarFromOdom(*tf_msg);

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
    const char* config_dir = std::getenv("HPS_CONFIG_DIR");
    if (config_dir == nullptr) {
        RCLCPP_WARN(this->get_logger(), "HPS_CONFIG_DIR is not set, skip world->map static TF");
        return false;
    }

    try {
        const std::string launch_yaml_path = std::string(config_dir) + "/launch.yaml";
        YAML::Node launch_config = YAML::LoadFile(launch_yaml_path);

        if (!launch_config["track"] || !launch_config["track"]["start_pose"]) {
            RCLCPP_WARN(this->get_logger(), "launch.yaml missing track.start_pose, skip world->map static TF");
            return false;
        }

        const YAML::Node start_pose = launch_config["track"]["start_pose"];

        const double x = start_pose["x"] ? start_pose["x"].as<double>() : 0.0;
        const double y = start_pose["y"] ? start_pose["y"].as<double>() : 0.0;
        const double z = start_pose["z"] ? start_pose["z"].as<double>() : 0.0;
        const double roll = start_pose["roll"] ? start_pose["roll"].as<double>() : 0.0;
        const double pitch = start_pose["pitch"] ? start_pose["pitch"].as<double>() : 0.0;
        const double yaw = start_pose["yaw"] ? start_pose["yaw"].as<double>() : 0.0;

        tf2::Quaternion q;
        q.setRPY(roll, pitch, yaw);

        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp = rclcpp::Time(0);
        transform.header.frame_id = "world";
        transform.child_frame_id = "map";
        transform.transform.translation.x = x;
        transform.transform.translation.y = y;
        transform.transform.translation.z = z;
        transform.transform.rotation.x = q.x();
        transform.transform.rotation.y = q.y();
        transform.transform.rotation.z = q.z();
        transform.transform.rotation.w = q.w();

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

bool TFPubNode::appendMapToLidarFromOdom(tf2_msgs::msg::TFMessage& tf_msg)
{
    std::lock_guard<std::mutex> lock(odom_mutex_);

    if (!has_odom_data_ || !latest_odom_msg_) {
        RCLCPP_DEBUG(this->get_logger(), "No /sim/odom data available yet, skip map->lidar dynamic TF");
        return false;
    }

    try {
        // 从 /sim/odom 获取位姿信息
        // /sim/odom 提供的是 world 坐标系下的车辆位姿
        // 我们需要将其转换为 map->lidar 的变换

        const auto& pose = latest_odom_msg_->pose.pose;

        // 发布 map -> lidar 变换
        geometry_msgs::msg::TransformStamped transform_map_to_lidar;
        transform_map_to_lidar.header.stamp = this->get_clock()->now();
        transform_map_to_lidar.header.frame_id = "map";
        transform_map_to_lidar.child_frame_id = "lidar";

        // 使用 /sim/odom 中的位置作为平移
        transform_map_to_lidar.transform.translation.x = pose.position.x;
        transform_map_to_lidar.transform.translation.y = pose.position.y;
        transform_map_to_lidar.transform.translation.z = pose.position.z;

        // 使用 /sim/odom 中的方向作为旋转（四元数）
        transform_map_to_lidar.transform.rotation = pose.orientation;

        tf_msg.transforms.push_back(transform_map_to_lidar);

        RCLCPP_DEBUG(this->get_logger(), "Published dynamic TF 'map_to_lidar': map -> lidar");
        return true;

    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Error appending map->lidar dynamic TF from /sim/odom: %s", e.what());
    }

    return false;
}

} // namespace hps
