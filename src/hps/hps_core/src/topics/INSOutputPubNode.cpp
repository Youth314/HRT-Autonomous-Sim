#include "hps_core/topics/INSOutputPubNode.h"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cctype>
#include <chrono>
#include <cmath>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <yaml-cpp/yaml.h>

namespace hps {
namespace {

constexpr double kDegToRad = M_PI / 180.0;
constexpr double kRadToDeg = 180.0 / M_PI;
constexpr double kMinCosLat = 1e-9;

std::string NormalizePublishMode(const std::string& publish_mode_raw) {
    std::string mode = publish_mode_raw;
    for (char& ch : mode) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    if (mode == "trigger") {
        return "Trigger";
    }
    if (mode == "timer") {
        return "Timer";
    }
    return "";
}

double WrapTo180(double angle_deg) {
    while (angle_deg > 180.0) {
        angle_deg -= 360.0;
    }
    while (angle_deg < -180.0) {
        angle_deg += 360.0;
    }
    return angle_deg;
}

} // namespace

INSOutputPubNode::INSOutputPubNode() : Node("ins_output_pub_node") {
    RCLCPP_INFO(this->get_logger(), "INSOutputPubNode has been started.");

    // 支持 Trigger / Timer 两种发布模式
    this->declare_parameter<int>("publish_rate", 10);
    this->declare_parameter<std::string>("publish_mode", "Timer");
    publish_rate_hz_ = this->get_parameter("publish_rate").as_int();
    publish_mode_ = NormalizePublishMode(this->get_parameter("publish_mode").as_string());

    if (publish_rate_hz_ <= 0) {
        RCLCPP_WARN(
            this->get_logger(), "Invalid publish_rate=%d, fallback to 10 Hz.", publish_rate_hz_);
        publish_rate_hz_ = 10;
    }
    if (publish_mode_.empty()) {
        RCLCPP_WARN(this->get_logger(), "Invalid publish_mode, fallback to Timer.");
        publish_mode_ = "Timer";
    }

    if (!LoadGeodeticConfig()) {
        RCLCPP_WARN(this->get_logger(), "Failed to load ins_output_pub.yaml, using defaults.");
    }

    // 创建 Odom 订阅者
    odom_subscription_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/sim/odom", 10, std::bind(&INSOutputPubNode::OnOdom, this, std::placeholders::_1));

    // 创建 INSOutput 发布者
    ins_output_publisher_ = this->create_publisher<ins_msgs::msg::INSOutput>("/INSOutput", 10);

    if (publish_mode_ == "Timer") {
        const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(1.0 / static_cast<double>(publish_rate_hz_)));
        publish_timer_ =
            this->create_wall_timer(period, std::bind(&INSOutputPubNode::OnPublishTimer, this));
    }

    RCLCPP_INFO(this->get_logger(),
                "Using publish_mode=%s, publish_rate=%d Hz.",
                publish_mode_.c_str(),
                publish_rate_hz_);
}

void INSOutputPubNode::OnOdom(const nav_msgs::msg::Odometry::SharedPtr msg) {
    if (publish_mode_ == "Trigger") {
        PublishFromOdom(msg);
        return;
    }

    std::lock_guard<std::mutex> lock(odom_mutex_);
    latest_odom_msg_ = msg;
    has_latest_odom_ = true;
}

void INSOutputPubNode::OnPublishTimer() {
    nav_msgs::msg::Odometry::SharedPtr odom_msg;
    {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        if (!has_latest_odom_) {
            return;
        }
        odom_msg = latest_odom_msg_;
    }

    PublishFromOdom(odom_msg);
}

void INSOutputPubNode::PublishFromOdom(const nav_msgs::msg::Odometry::SharedPtr msg) {
    ins_msgs::msg::INSOutput ins_msg;

    // frame_id 固定为 base_link，时间戳沿用仿真侧时间。
    ins_msg.header.stamp = msg->header.stamp;
    ins_msg.header.frame_id = "base_link";

    // 角速度、线速度按输出坐标系重映射：输出为 前=y, 右=x, 上=z
    // ROS (msg) 为 x: forward, y: left, z: up
    // 我们希望输出 x_out = -y_ros (right), y_out = x_ros (front), z_out = z_ros (up)
    ins_msg.angular_velocity.x = -msg->twist.twist.angular.y;
    ins_msg.angular_velocity.y = msg->twist.twist.angular.x;
    ins_msg.angular_velocity.z = msg->twist.twist.angular.z;

    ins_msg.liner_velocity.x = -msg->twist.twist.linear.y;
    ins_msg.liner_velocity.y = msg->twist.twist.linear.x;
    ins_msg.liner_velocity.z = msg->twist.twist.linear.z;

    // x/y 为 0，z 为重力加速度 9.81。
    ins_msg.liner_acceleration.x = 0.0;
    ins_msg.liner_acceleration.y = 0.0;
    ins_msg.liner_acceleration.z = 9.81;

    // 当前实现将该字段写为线速度值，而非精度统计量。
    ins_msg.liner_velocity_accuracy = ins_msg.liner_velocity;

    // 姿态四元数转 RPY，heading/pitch 以角度（deg）输出，并约束到 [-180, 180]。
    // 姿态需根据输出坐标系（前y 右x 上z）做基坐标变换。
    // 通过旋转矩阵变换：C 将 ROS 坐标分量映射到目标坐标系分量：
    // x_out = -y_ros, y_out = x_ros, z_out = z_ros
    tf2::Quaternion q(msg->pose.pose.orientation.x,
                      msg->pose.pose.orientation.y,
                      msg->pose.pose.orientation.z,
                      msg->pose.pose.orientation.w);

    double roll_rad = 0.0;
    double pitch_rad = 0.0;
    double yaw_rad = 0.0;

    tf2::Matrix3x3 R_ros(q);
    // C maps ROS components to output components: [x_out; y_out; z_out] = C * [x_ros; y_ros; z_ros]
    tf2::Matrix3x3 C(0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0);

    tf2::Matrix3x3 R_target = C * R_ros * C.transpose();
    R_target.getRPY(roll_rad, pitch_rad, yaw_rad);

    const double heading_deg = -WrapTo180(yaw_rad * kRadToDeg);
    const double pitch_deg = WrapTo180(pitch_rad * kRadToDeg);

    // 仅写 rpy_angle.yaw；roll/pitch 保持默认 0。
    ins_msg.rpy_angle.yaw = heading_deg;

    // ENU 近似映射到地理坐标（球体模型）。
    // 由于输出坐标系为 前=y, 右=x, 上=z，映射到地理时使用：
    // north (lat) <- y_out = x_ros
    // east  (lon) <- x_out = -y_ros
    const double ref_lat_rad = reference_latitude_deg_ * kDegToRad;
    const double cos_lat = std::cos(ref_lat_rad);

    const double north_m = msg->pose.pose.position.x; // x_ros -> forward -> north (y_out)
    const double east_m = -msg->pose.pose.position.y; // -y_ros -> right -> east (x_out)

    ins_msg.latitude = reference_latitude_deg_ + (north_m / earth_radius_m_) * kRadToDeg;
    if (std::abs(cos_lat) > kMinCosLat) {
        ins_msg.longitude =
            reference_longitude_deg_ + (east_m / (earth_radius_m_ * cos_lat)) * kRadToDeg;
    } else {
        ins_msg.longitude = reference_longitude_deg_;
    }
    ins_msg.altitude = reference_altitude_m_ + msg->pose.pose.position.z;

    // gnss_* 直接复用当前地理解算结果。
    ins_msg.gnss_latitude = ins_msg.latitude;
    ins_msg.gnss_longitude = ins_msg.longitude;
    ins_msg.gnss_altitude = ins_msg.altitude;
    ins_msg.gnss_heading = heading_deg;
    ins_msg.gnss_pitch = pitch_deg;

    ins_msg.satellite_position_status = 50;
    ins_msg.satellite_orientation_status = ins_msgs::msg::INSOutput::STATUS_NARROW_INT; // 50

    ins_msg.ins_status = 2;

    ins_output_publisher_->publish(ins_msg);
}

bool INSOutputPubNode::LoadGeodeticConfig() {
    const std::string package_share = ament_index_cpp::get_package_share_directory("hps_core");
    const std::string config_path = package_share + "/config/ins_output_pub.yaml";

    YAML::Node root;
    try {
        root = YAML::LoadFile(config_path);
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Failed to load %s: %s", config_path.c_str(), e.what());
        return false;
    }

    if (!root["geodetic"]) {
        RCLCPP_ERROR(this->get_logger(), "%s missing key: geodetic", config_path.c_str());
        return false;
    }

    const auto geodetic = root["geodetic"];
    if (geodetic["reference_latitude_deg"]) {
        reference_latitude_deg_ = geodetic["reference_latitude_deg"].as<double>();
    }
    if (geodetic["reference_longitude_deg"]) {
        reference_longitude_deg_ = geodetic["reference_longitude_deg"].as<double>();
    }
    if (geodetic["reference_altitude_m"]) {
        reference_altitude_m_ = geodetic["reference_altitude_m"].as<double>();
    }
    if (geodetic["earth_radius_m"]) {
        earth_radius_m_ = geodetic["earth_radius_m"].as<double>();
    }

    if (reference_latitude_deg_ < -90.0 || reference_latitude_deg_ > 90.0) {
        RCLCPP_WARN(this->get_logger(),
                    "Invalid reference_latitude_deg=%.6f, fallback to 35.0.",
                    reference_latitude_deg_);
        reference_latitude_deg_ = 35.0;
    }
    if (earth_radius_m_ <= 0.0) {
        RCLCPP_WARN(this->get_logger(),
                    "Invalid earth_radius_m=%.3f, fallback to 6378137.0.",
                    earth_radius_m_);
        earth_radius_m_ = 6378137.0;
    }

    RCLCPP_INFO(this->get_logger(),
                "Loaded ins_output_pub geodetic config: lat=%.6f, lon=%.6f, alt=%.2f, R=%.1f",
                reference_latitude_deg_,
                reference_longitude_deg_,
                reference_altitude_m_,
                earth_radius_m_);
    return true;
}

} // namespace hps
