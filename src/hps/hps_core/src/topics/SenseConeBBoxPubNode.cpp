#include "hps_core/topics/SenseConeBBoxPubNode.h"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <nlohmann/json.hpp>
#include <yaml-cpp/yaml.h>

#include <chrono>
#include <cmath>
#include <cctype>
#include <cstdlib>
#include <fstream>

#include <tf2/LinearMath/Quaternion.h>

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
: Node("sense_cone_bbox_pub_node")
{
    RCLCPP_INFO(this->get_logger(), "SenseConeBBoxPubNode has been started.");

    t_world_map_.setIdentity();
    t_world_vehicle_.setIdentity();

    // 发布器初始化
    sense_cone_bbox_pub_ = this->create_publisher<vision_msgs::msg::Detection3DArray>("/sense_cone_bbox", 10);

    // 订阅仿真激光雷达点云，仅在时间戳来源配置为 lidar 时用于对齐 /sense_cone_bbox 时间戳语义
    lidar_points_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/sim/lidar/points", 10,
        std::bind(&SenseConeBBoxPubNode::OnLidarPoints, this, std::placeholders::_1));

    // 订阅 /tf_static，读取 world->map 变换
    auto tf_static_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    tf_static_sub_ = this->create_subscription<tf2_msgs::msg::TFMessage>(
        "/tf_static", tf_static_qos,
        std::bind(&SenseConeBBoxPubNode::OnTfStatic, this, std::placeholders::_1));

    // 订阅仿真里程计，读取车辆在 world 坐标系下位姿
    sim_odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/sim/odom", 10,
        std::bind(&SenseConeBBoxPubNode::OnSimOdom, this, std::placeholders::_1));

    if (!LoadNodeConfig())
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to load sense_cone_bbox config.");
    }

    if (!LoadTrackCones())
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to load track cones, node will publish empty detections.");
    }

    // 发布频率仅由节点参数决定，且当前节点仅支持 Timer 模式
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
        RCLCPP_WARN(this->get_logger(),
            "publish_mode is not Timer for /sense_cone_bbox, fallback to Timer.");
        publish_mode_ = "Timer";
    }

    RCLCPP_INFO(this->get_logger(),
        "Using publish_mode=%s, publish_rate=%d Hz, timestamp_source=%s.",
        publish_mode_.c_str(), publish_rate_hz_, timestamp_source_.c_str());

    // 定时器初始化
    publish_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(1000 / publish_rate_hz_),
        std::bind(&SenseConeBBoxPubNode::PublishSenseConeBBox, this)
    );
}

bool SenseConeBBoxPubNode::LoadNodeConfig()
{
    const std::string package_share = ament_index_cpp::get_package_share_directory("hps_core");
    const std::string config_path = package_share + "/config/sense_cone_bbox.yaml";

    YAML::Node config;
    try
    {
        config = YAML::LoadFile(config_path);
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to load sense_cone_bbox config: %s, err: %s",
            config_path.c_str(), e.what());
        return false;
    }

    if (!config["lidar"])
    {
        RCLCPP_ERROR(this->get_logger(), "lidar config missing key: lidar");
        return false;
    }

    const YAML::Node lidar = config["lidar"];
    const YAML::Node mount = lidar["mount"];

    if (!mount)
    {
        RCLCPP_ERROR(this->get_logger(), "lidar config missing key: lidar.mount");
        return false;
    }

    lidar_config_.mount_x = mount["x"].as<double>();
    lidar_config_.mount_y = mount["y"].as<double>();
    lidar_config_.mount_z = mount["z"].as<double>();
    lidar_config_.mount_yaw = mount["yaw"].as<double>();
    lidar_config_.range_min = lidar["range_min"].as<double>();
    lidar_config_.range_max = lidar["range_max"].as<double>();
    lidar_config_.fov_deg = lidar["fov_deg"].as<double>();

    const std::string timestamp_source_raw = config["publish"] && config["publish"]["timestamp_source"]
        ? config["publish"]["timestamp_source"].as<std::string>()
        : "system";
    timestamp_source_ = NormalizeTimestampSource(timestamp_source_raw);
    if (timestamp_source_.empty())
    {
        RCLCPP_WARN(this->get_logger(),
            "Invalid publish.timestamp_source=%s in %s, fallback to System.",
            timestamp_source_raw.c_str(), config_path.c_str());
        timestamp_source_ = "System";
    }

    return true;
}

bool SenseConeBBoxPubNode::LoadTrackCones()
{
    cones_.clear();

    const char* config_dir_env = std::getenv("HPS_CONFIG_DIR");
    if (config_dir_env == nullptr)
    {
        RCLCPP_ERROR(this->get_logger(), "HPS_CONFIG_DIR is not set.");
        return false;
    }

    const std::string launch_yaml_path = std::string(config_dir_env) + "/launch.yaml";
    YAML::Node launch_config;
    try
    {
        launch_config = YAML::LoadFile(launch_yaml_path);
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to load launch.yaml: %s, err: %s",
            launch_yaml_path.c_str(), e.what());
        return false;
    }

    if (!launch_config["track"] || !launch_config["track"]["name"])
    {
        RCLCPP_ERROR(this->get_logger(), "launch.yaml missing key: track.name");
        return false;
    }

    const std::string track_name = launch_config["track"]["name"].as<std::string>();
    const std::string package_share = ament_index_cpp::get_package_share_directory("hps_core");
    const std::string track_json_path = package_share + "/tracks/" + track_name + ".json";

    std::ifstream ifs(track_json_path);
    if (!ifs.is_open())
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to open track json: %s", track_json_path.c_str());
        return false;
    }

    nlohmann::json track_json;
    try
    {
        ifs >> track_json;
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to parse track json: %s, err: %s",
            track_json_path.c_str(), e.what());
        return false;
    }

    if (!track_json.contains("cones") || !track_json["cones"].is_array())
    {
        RCLCPP_ERROR(this->get_logger(), "track json missing cones array: %s", track_json_path.c_str());
        return false;
    }

    for (const auto& cone_json : track_json["cones"])
    {
        ConeInfo cone;
        cone.name = cone_json.value("name", "");
        cone.color = cone_json.value("color", "");
        cone.size = cone_json.value("size", "");
        cone.x = cone_json.value("x", 0.0);
        cone.y = cone_json.value("y", 0.0);
        cone.z = cone_json.value("z", 0.0);
        cone.yaw = cone_json.value("yaw", 0.0);
        cones_.push_back(cone);
    }

    RCLCPP_INFO(this->get_logger(), "Loaded %zu cones from %s", cones_.size(), track_json_path.c_str());
    return true;
}

void SenseConeBBoxPubNode::OnLidarPoints(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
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

    t_world_vehicle_ = tf2::Transform(q, t);
    has_world_to_vehicle_pose_ = true;
}

bool SenseConeBBoxPubNode::IsConeVisibleInLidar(const tf2::Vector3& cone_in_map, const tf2::Transform& t_map_lidar) const
{
    const tf2::Vector3 cone_in_lidar = t_map_lidar.inverse() * cone_in_map;

    const double range = std::sqrt(
        cone_in_lidar.x() * cone_in_lidar.x() +
        cone_in_lidar.y() * cone_in_lidar.y() +
        cone_in_lidar.z() * cone_in_lidar.z());

    if (range < lidar_config_.range_min || range > lidar_config_.range_max)
    {
        return false;
    }

    if (cone_in_lidar.x() <= 0.0)
    {
        return false;
    }

    const double azimuth_deg = std::abs(std::atan2(cone_in_lidar.y(), cone_in_lidar.x()) * 180.0 / M_PI);
    return azimuth_deg <= lidar_config_.fov_deg * 0.5;
}

std::string SenseConeBBoxPubNode::ResolveClassIdFromColor(const std::string& cone_color) const
{
    std::string color_lower;
    color_lower.reserve(cone_color.size());
    for (const char c : cone_color)
    {
        color_lower.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
    }

    if (color_lower == "red")
    {
        return "0";
    }
    if (color_lower == "blue")
    {
        return "1";
    }
    if (color_lower == "yellow")
    {
        return "2";
    }
    return "100";
}

void SenseConeBBoxPubNode::PublishSenseConeBBox()
{
    const bool use_lidar_timestamp = (timestamp_source_ == "Lidar");
    if (!has_world_to_map_tf_ || !has_world_to_vehicle_pose_)
    {
        return;
    }

    if (use_lidar_timestamp && !has_lidar_stamp_)
    {
        return;
    }

    const tf2::Transform t_map_world = t_world_map_.inverse();
    const tf2::Transform t_map_vehicle = t_map_world * t_world_vehicle_;

    tf2::Quaternion q_vehicle_lidar;
    q_vehicle_lidar.setRPY(0.0, 0.0, lidar_config_.mount_yaw);
    const tf2::Transform t_vehicle_lidar(q_vehicle_lidar,
        tf2::Vector3(lidar_config_.mount_x, lidar_config_.mount_y, lidar_config_.mount_z));
    const tf2::Transform t_map_lidar = t_map_vehicle * t_vehicle_lidar;

    vision_msgs::msg::Detection3DArray cone_detection_arr;
    if (use_lidar_timestamp)
    {
        cone_detection_arr.header.stamp = latest_lidar_stamp_;
    }
    else
    {
        cone_detection_arr.header.stamp = rclcpp::Clock(RCL_SYSTEM_TIME).now();
    }
    cone_detection_arr.header.frame_id = "map";

    int detection_id = 0;
    for (const auto& cone : cones_)
    {
        const tf2::Vector3 p_world(cone.x, cone.y, cone.z);
        const tf2::Vector3 p_map = t_map_world * p_world;

        if (!IsConeVisibleInLidar(p_map, t_map_lidar))
        {
            continue;
        }
        const tf2::Vector3 p_lidar = t_map_lidar.inverse() * p_map;

        vision_msgs::msg::Detection3D cone_detection;
        cone_detection.header = cone_detection_arr.header;
        cone_detection.id = std::to_string(detection_id++);

        cone_detection.bbox.center.position.x = p_lidar.x();
        cone_detection.bbox.center.position.y = p_lidar.y();
        cone_detection.bbox.center.position.z = p_lidar.z();

        tf2::Quaternion q_world_cone;
        q_world_cone.setRPY(0.0, 0.0, cone.yaw);
        const tf2::Quaternion q_map_cone = t_map_world.getRotation() * q_world_cone;
        const tf2::Quaternion q_lidar_cone = t_map_lidar.inverse().getRotation() * q_map_cone;
        cone_detection.bbox.center.orientation.x = q_lidar_cone.x();
        cone_detection.bbox.center.orientation.y = q_lidar_cone.y();
        cone_detection.bbox.center.orientation.z = q_lidar_cone.z();
        cone_detection.bbox.center.orientation.w = q_lidar_cone.w();

        cone_detection.bbox.size.x = 0.2;
        cone_detection.bbox.size.y = 0.2;
        cone_detection.bbox.size.z = 0.5;

        vision_msgs::msg::ObjectHypothesisWithPose hypothesis;
        hypothesis.hypothesis.class_id = ResolveClassIdFromColor(cone.color);
        hypothesis.hypothesis.score = 1.0;
        hypothesis.pose.pose = cone_detection.bbox.center;
        cone_detection.results.push_back(hypothesis);

        cone_detection_arr.detections.push_back(cone_detection);
    }

    sense_cone_bbox_pub_->publish(cone_detection_arr);
}

} // namespace hps
