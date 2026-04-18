#include "hps_core/track/SenseConeBBoxPubNode.h"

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
    if (mode == "trigger")
    {
        return "Trigger";
    }
    if (mode == "timer")
    {
        return "Timer";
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

    // 订阅仿真雷达点云，仅用于对齐 /sense_cone_bbox 时间戳语义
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

    if (!LoadRadarConfig())
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to load radar config.");
    }

    if (!LoadTrackCones())
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to load track cones, node will publish empty detections.");
    }

    // launch 参数优先于配置文件，且当前节点仅支持 Timer 模式
    this->declare_parameter<int>("publish_rate", publish_rate_hz_);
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
        RCLCPP_WARN(this->get_logger(), "Invalid publish_mode, fallback to Timer.");
        publish_mode_ = "Timer";
    }
    else if (publish_mode_ == "Trigger")
    {
        RCLCPP_WARN(this->get_logger(),
            "publish_mode=Trigger is not supported for /sense_cone_bbox, fallback to Timer.");
        publish_mode_ = "Timer";
    }

    RCLCPP_INFO(this->get_logger(), "Using publish_mode=%s, publish_rate=%d Hz.",
        publish_mode_.c_str(), publish_rate_hz_);

    // 定时器初始化
    publish_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(1000 / publish_rate_hz_),
        std::bind(&SenseConeBBoxPubNode::PublishSenseConeBBox, this)
    );
}

bool SenseConeBBoxPubNode::LoadRadarConfig()
{
    const std::string package_share = ament_index_cpp::get_package_share_directory("hps_core");
    const std::string radar_config_path = package_share + "/config/sense_cone_bbox.yaml";

    YAML::Node config;
    try
    {
        config = YAML::LoadFile(radar_config_path);
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to load radar config: %s, err: %s",
            radar_config_path.c_str(), e.what());
        return false;
    }

    if (!config["radar"])
    {
        RCLCPP_ERROR(this->get_logger(), "radar config missing key: radar");
        return false;
    }

    const YAML::Node radar = config["radar"];
    const YAML::Node mount = radar["mount"];

    if (!mount)
    {
        RCLCPP_ERROR(this->get_logger(), "radar config missing key: radar.mount");
        return false;
    }

    radar_config_.mount_x = mount["x"].as<double>();
    radar_config_.mount_y = mount["y"].as<double>();
    radar_config_.mount_z = mount["z"].as<double>();
    radar_config_.mount_yaw = mount["yaw"].as<double>();
    radar_config_.range_min = radar["range_min"].as<double>();
    radar_config_.range_max = radar["range_max"].as<double>();
    radar_config_.fov_deg = radar["fov_deg"].as<double>();

    if (config["publish_rate_hz"])
    {
        publish_rate_hz_ = config["publish_rate_hz"].as<int>();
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

bool SenseConeBBoxPubNode::IsConeVisibleInRadar(const tf2::Vector3& cone_in_map, const tf2::Transform& t_map_radar) const
{
    const tf2::Vector3 cone_in_radar = t_map_radar.inverse() * cone_in_map;

    const double range = std::sqrt(
        cone_in_radar.x() * cone_in_radar.x() +
        cone_in_radar.y() * cone_in_radar.y() +
        cone_in_radar.z() * cone_in_radar.z());

    if (range < radar_config_.range_min || range > radar_config_.range_max)
    {
        return false;
    }

    if (cone_in_radar.x() <= 0.0)
    {
        return false;
    }

    const double azimuth_deg = std::abs(std::atan2(cone_in_radar.y(), cone_in_radar.x()) * 180.0 / M_PI);
    return azimuth_deg <= radar_config_.fov_deg * 0.5;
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
    if (!has_lidar_stamp_ || !has_world_to_map_tf_ || !has_world_to_vehicle_pose_)
    {
        return;
    }

    const tf2::Transform t_map_world = t_world_map_.inverse();
    const tf2::Transform t_map_vehicle = t_map_world * t_world_vehicle_;

    tf2::Quaternion q_vehicle_radar;
    q_vehicle_radar.setRPY(0.0, 0.0, radar_config_.mount_yaw);
    const tf2::Transform t_vehicle_radar(q_vehicle_radar,
        tf2::Vector3(radar_config_.mount_x, radar_config_.mount_y, radar_config_.mount_z));
    const tf2::Transform t_map_radar = t_map_vehicle * t_vehicle_radar;

    vision_msgs::msg::Detection3DArray cone_detection_arr;
    cone_detection_arr.header.stamp = latest_lidar_stamp_;
    // 兼容当前上游/联调约定，这里先使用 lidar 坐标系输出；
    // 按真实感知语义，该话题更推荐使用 map 坐标系。
    cone_detection_arr.header.frame_id = "lidar";

    int detection_id = 0;
    for (const auto& cone : cones_)
    {
        const tf2::Vector3 p_world(cone.x, cone.y, cone.z);
        const tf2::Vector3 p_map = t_map_world * p_world;

        if (!IsConeVisibleInRadar(p_map, t_map_radar))
        {
            continue;
        }
        const tf2::Vector3 p_radar = t_map_radar.inverse() * p_map;

        vision_msgs::msg::Detection3D cone_detection;
        cone_detection.header = cone_detection_arr.header;
        cone_detection.id = std::to_string(detection_id++);

        cone_detection.bbox.center.position.x = p_radar.x();
        cone_detection.bbox.center.position.y = p_radar.y();
        cone_detection.bbox.center.position.z = p_radar.z();

        tf2::Quaternion q_world_cone;
        q_world_cone.setRPY(0.0, 0.0, cone.yaw);
        const tf2::Quaternion q_map_cone = t_map_world.getRotation() * q_world_cone;
        const tf2::Quaternion q_radar_cone = t_map_radar.inverse().getRotation() * q_map_cone;
        cone_detection.bbox.center.orientation.x = q_radar_cone.x();
        cone_detection.bbox.center.orientation.y = q_radar_cone.y();
        cone_detection.bbox.center.orientation.z = q_radar_cone.z();
        cone_detection.bbox.center.orientation.w = q_radar_cone.w();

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
