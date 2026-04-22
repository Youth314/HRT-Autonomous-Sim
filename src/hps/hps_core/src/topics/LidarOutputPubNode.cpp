#include "hps_core/topics/LidarOutputPubNode.h"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <nlohmann/json.hpp>
#include <yaml-cpp/yaml.h>

#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>

#include <jsk_recognition_msgs/msg/bounding_box.hpp>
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

} // namespace

LidarOutputPubNode::LidarOutputPubNode() : Node("lidar_output_pub_node")
{
    RCLCPP_INFO(this->get_logger(), "LidarOutputPubNode has been started.");
    t_world_map_.setIdentity();
    t_world_vehicle_.setIdentity();

    // 当前节点仅支持 Timer 模式，保留参数用于兼容 launch/rqt 配置
    this->declare_parameter<int>("publish_rate", 10);
    this->declare_parameter<std::string>("publish_mode", "Timer");
    lidar_output_pub_rate_ = this->get_parameter("publish_rate").as_int();
    publish_mode_ = NormalizePublishMode(this->get_parameter("publish_mode").as_string());

    if (lidar_output_pub_rate_ <= 0)
    {
        RCLCPP_WARN(this->get_logger(), "Invalid publish_rate=%d, fallback to 10 Hz.", lidar_output_pub_rate_);
        lidar_output_pub_rate_ = 10;
    }
    if (publish_mode_.empty())
    {
        RCLCPP_WARN(this->get_logger(),
            "publish_mode is not Timer for /lidar_output, fallback to Timer.");
        publish_mode_ = "Timer";
    }

    if (!LoadLidarConfig())
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to load lidar config.");
    }

    if (!LoadTrackCones())
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to load track cones, /lidar_output will be empty.");
    }

    lidar_output_pub_ = this->create_publisher<lidar_msgs::msg::LidarOutput>("/lidar_output", 10);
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

    publish_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(1000 / lidar_output_pub_rate_),
        std::bind(&LidarOutputPubNode::PublishLidarOutput, this));

    RCLCPP_INFO(this->get_logger(), "Using publish_mode=%s, publish_rate=%d Hz.",
        publish_mode_.c_str(), lidar_output_pub_rate_);
}

bool LidarOutputPubNode::LoadTrackCones()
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

    RCLCPP_INFO(this->get_logger(), "Loaded %zu cones from track json.", cones_.size());
    return true;
}

bool LidarOutputPubNode::LoadLidarConfig()
{
    const std::string package_share = ament_index_cpp::get_package_share_directory("hps_core");
    // /lidar_output 的独立配置，避免与 /sense_cone_bbox 共用配置文件。
    const std::string lidar_config_path = package_share + "/config/lidar_output.yaml";

    YAML::Node config;
    try
    {
        config = YAML::LoadFile(lidar_config_path);
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to load lidar config: %s, err: %s",
            lidar_config_path.c_str(), e.what());
        return false;
    }

    if (!config["lidar"] || !config["lidar"]["mount"])
    {
        RCLCPP_ERROR(this->get_logger(), "lidar config missing key: lidar.mount");
        return false;
    }

    const YAML::Node lidar = config["lidar"];
    const YAML::Node mount = lidar["mount"];
    lidar_config_.mount_x = mount["x"].as<double>();
    lidar_config_.mount_y = mount["y"].as<double>();
    lidar_config_.mount_z = mount["z"].as<double>();
    lidar_config_.mount_yaw = mount["yaw"].as<double>();
    lidar_config_.range_min = lidar["range_min"].as<double>();
    lidar_config_.range_max = lidar["range_max"].as<double>();
    lidar_config_.fov_deg = lidar["fov_deg"].as<double>();

    range_min_sq_ = lidar_config_.range_min * lidar_config_.range_min;
    range_max_sq_ = lidar_config_.range_max * lidar_config_.range_max;
    tan_half_fov_ = std::tan(lidar_config_.fov_deg * 0.5 * M_PI / 180.0);
    return true;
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

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        t_world_vehicle_ = tf2::Transform(q, t);
        has_world_to_vehicle_pose_ = true;
        // /lidar_output 的 header.stamp 约定直接对齐 /sim/odom 时间戳。
        latest_odom_stamp_ = msg->header.stamp;
        has_odom_stamp_ = true;
    }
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
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                t_world_map_ = tf2::Transform(q, t);
                has_world_to_map_tf_ = true;
            }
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

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        // RESET 后清空增量建图结果，并等待新的里程计时间戳驱动发布。
        incremental_cones_.clear();
        incremental_cone_names_.clear();
        next_unique_value_ = 1.0;
        has_world_to_vehicle_pose_ = false;
        has_odom_stamp_ = false;
        t_world_vehicle_.setIdentity();
    }

    RCLCPP_INFO(this->get_logger(), "Received RESET from /core/racecar_event, incremental map has been reset.");
}

bool LidarOutputPubNode::IsConeVisibleInLidar(const tf2::Vector3& cone_in_map, const tf2::Transform& t_lidar_map) const
{
    const tf2::Vector3 cone_in_lidar = t_lidar_map * cone_in_map;
    const double x = cone_in_lidar.x();
    const double y = cone_in_lidar.y();
    const double z = cone_in_lidar.z();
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

int LidarOutputPubNode::ResolveLabelFromColor(const std::string& cone_color) const
{
    std::string color_lower;
    color_lower.reserve(cone_color.size());
    for (const char c : cone_color)
    {
        color_lower.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
    }

    if (color_lower == "red")
    {
        return 0;
    }
    if (color_lower == "blue")
    {
        return 1;
    }
    if (color_lower == "yellow")
    {
        return 2;
    }
    return 100;
}

tf2::Quaternion LidarOutputPubNode::ResolveConeOrientationInMap(double cone_yaw) const
{
    tf2::Quaternion q_map_cone;
    q_map_cone.setRPY(0.0, 0.0, cone_yaw);
    return q_map_cone;
}

void LidarOutputPubNode::UpdateIncrementalMap(const std::string& cone_name, int label,
    const tf2::Vector3& position_map, const tf2::Quaternion& orientation_map)
{
    if (!incremental_cone_names_.insert(cone_name).second)
    {
        // 已入图目标不再更新，保持“仅增量新增”的建图假设。
        return;
    }

    IncrementalCone cone;
    cone.cone_name = cone_name;
    cone.label = label;
    cone.unique_value = next_unique_value_;
    next_unique_value_ += 1.0;
    cone.position_map = position_map;
    cone.orientation_map = orientation_map;
    incremental_cones_.push_back(cone);
}

void LidarOutputPubNode::PublishLidarOutput()
{
    tf2::Transform t_world_map;
    tf2::Transform t_world_vehicle;
    rclcpp::Time odom_stamp;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!has_world_to_map_tf_ || !has_world_to_vehicle_pose_ || !has_odom_stamp_)
        {
            return;
        }
        t_world_map = t_world_map_;
        t_world_vehicle = t_world_vehicle_;
        odom_stamp = latest_odom_stamp_;
    }

    // 坐标链路：world->map 与 world->vehicle 组合得到 map->vehicle。
    const tf2::Transform t_map_world = t_world_map.inverse();
    const tf2::Transform t_map_vehicle = t_map_world * t_world_vehicle;

    tf2::Quaternion q_vehicle_lidar;
    q_vehicle_lidar.setRPY(0.0, 0.0, lidar_config_.mount_yaw);
    const tf2::Transform t_vehicle_lidar(q_vehicle_lidar,
        tf2::Vector3(lidar_config_.mount_x, lidar_config_.mount_y, lidar_config_.mount_z));
    // 再叠加 vehicle->lidar 外参，得到 map->lidar，用于视野筛选。
    const tf2::Transform t_map_lidar = t_map_vehicle * t_vehicle_lidar;
    const tf2::Transform t_lidar_map = t_map_lidar.inverse();

    for (const auto& cone : cones_)
    {
        const tf2::Vector3 p_world(cone.x, cone.y, cone.z);
        const tf2::Vector3 p_map = t_map_world * p_world;
        if (!IsConeVisibleInLidar(p_map, t_lidar_map))
        {
            continue;
        }

        // 可见目标进入增量地图，后续发布全局累计结果。
        const int label = ResolveLabelFromColor(cone.color);
        const tf2::Quaternion q_map_cone = t_map_world.getRotation() * ResolveConeOrientationInMap(cone.yaw);
        UpdateIncrementalMap(cone.name, label, p_map, q_map_cone);
    }

    lidar_msgs::msg::LidarOutput msg;
    msg.header.frame_id = "map";
    msg.header.stamp = odom_stamp;
    msg.global_bounding_box_array.header = msg.header;
    msg.global_bounding_box_array.boxes.reserve(incremental_cones_.size());

    for (const auto& cone : incremental_cones_)
    {
        jsk_recognition_msgs::msg::BoundingBox bbox;
        bbox.header = msg.header;
        bbox.pose.position.x = cone.position_map.x();
        bbox.pose.position.y = cone.position_map.y();
        bbox.pose.position.z = cone.position_map.z();
        bbox.pose.orientation.x = cone.orientation_map.x();
        bbox.pose.orientation.y = cone.orientation_map.y();
        bbox.pose.orientation.z = cone.orientation_map.z();
        bbox.pose.orientation.w = cone.orientation_map.w();
        bbox.dimensions.x = 0.2;
        bbox.dimensions.y = 0.2;
        bbox.dimensions.z = 0.5;
        bbox.label = cone.label;
        bbox.value = cone.unique_value;
        msg.global_bounding_box_array.boxes.push_back(bbox);
    }

    // 按需求保持 local_bounding_box_array 与 pose 默认值，不进行填充。
    lidar_output_pub_->publish(msg);
}

} // namespace hps
