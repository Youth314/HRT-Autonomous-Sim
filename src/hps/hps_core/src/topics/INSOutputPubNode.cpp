#include "hps_core/topics/INSOutputPubNode.h"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <algorithm>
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

INSOutputPubNode::INSOutputPubNode() : common::ManagedNode("ins_output_pub_node") {
    RCLCPP_DEBUG(this->get_logger(), "INSOutputPubNode has been started.");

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
    LoadNoiseConfig();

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

    // 获取位置和姿态信息（normal 模式下对 odom 源量注入高斯噪声，stddev=0 的分量无影响）
    const bool noise_enabled = (this->noise_mode_ == "normal");
    const double odom_x = msg->pose.pose.position.x
        + (noise_enabled ? this->noise_rng_.Sample(this->noise_stddev_x_) : 0.0);
    const double odom_y = msg->pose.pose.position.y
        + (noise_enabled ? this->noise_rng_.Sample(this->noise_stddev_y_) : 0.0);
    const double odom_z = msg->pose.pose.position.z
        + (noise_enabled ? this->noise_rng_.Sample(this->noise_stddev_z_) : 0.0);
    const double linear_vel_x = msg->twist.twist.linear.x
        + (noise_enabled ? this->noise_rng_.Sample(this->noise_stddev_vx_) : 0.0);
    const double linear_vel_y = msg->twist.twist.linear.y
        + (noise_enabled ? this->noise_rng_.Sample(this->noise_stddev_vy_) : 0.0);
    const double linear_vel_z = msg->twist.twist.linear.z
        + (noise_enabled ? this->noise_rng_.Sample(this->noise_stddev_vz_) : 0.0);

    tf2::Quaternion q(msg->pose.pose.orientation.x,
                      msg->pose.pose.orientation.y,
                      msg->pose.pose.orientation.z,
                      msg->pose.pose.orientation.w);

    double roll_rad = 0.0;
    double pitch_rad = 0.0;
    double yaw_rad = 0.0;

    tf2::Matrix3x3 R_ros(q);
    R_ros.getRPY(roll_rad, pitch_rad, yaw_rad);

    // 根据Subscriber的GNSS2Car逻辑反向映射
    // Subscriber期望的坐标系：前y, 右x, 上z
    // Odometry坐标系：x forward, y left, z up
    // 需要的映射：odom_x -> north(y), odom_y -> -east(x)
    const double north_m = odom_x;    // odom_x为前向，对应地理north
    const double east_m = -odom_y;    // odom_y为左向，取反为右向east
    const double up_m = odom_z;       // odom_z为上向

    // 反向映射：地理坐标 -> 经纬度
    // plane_x = (R + alt) * cos(lat) * (lon - lon_ref)  -> east
    // plane_y = (R + alt) * (lat - lat_ref)             -> north
    const double ref_lat_rad = reference_latitude_deg_ * kDegToRad;
    const double cos_lat = std::cos(ref_lat_rad);

    ins_msg.altitude = reference_altitude_m_ + up_m;

    ins_msg.latitude = reference_latitude_deg_ + (north_m / earth_radius_m_) * kRadToDeg;
    if (std::abs(cos_lat) > kMinCosLat) {
        ins_msg.longitude =
            reference_longitude_deg_ + (east_m / (earth_radius_m_ * cos_lat)) * kRadToDeg;
    } else {
        ins_msg.longitude = reference_longitude_deg_;
    }

    // 角速度、线速度按照车体坐标系映射
    // ROS Odometry: x forward, y left, z up
    // Subscriber期望: x right, y forward, z up
    // 映射关系: x_out = -y_ros, y_out = x_ros, z_out = z_ros
    ins_msg.angular_velocity.x = -msg->twist.twist.angular.y;
    ins_msg.angular_velocity.y = msg->twist.twist.angular.x;
    ins_msg.angular_velocity.z = msg->twist.twist.angular.z;

    ins_msg.liner_velocity.x = -linear_vel_y;
    ins_msg.liner_velocity.y = linear_vel_x;
    ins_msg.liner_velocity.z = linear_vel_z;

    // x/y 为 0，z 为重力加速度 9.81。
    ins_msg.liner_acceleration.x = 0.0;
    ins_msg.liner_acceleration.y = 0.0;
    ins_msg.liner_acceleration.z = 9.81;

    // 当前实现将该字段写为线速度值，而非精度统计量。
    ins_msg.liner_velocity_accuracy = ins_msg.liner_velocity;

    // 姿态转换：根据Subscriber的期望坐标系转换RPY
    // Subscriber期望坐标系: 前y, 右x, 上z
    // roll对应绕y轴旋转，右倾为正
    // pitch对应绕x轴旋转，抬头为正
    // yaw对应z轴旋转，正北顺时针为正
    // ROS坐标系需要转换为车体坐标系: x->y, y->-x, z->z
    tf2::Matrix3x3 C(0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0);
    tf2::Matrix3x3 R_target = C * R_ros * C.transpose();

    double roll_out = 0.0;
    double pitch_out = 0.0;
    double yaw_out = 0.0;
    R_target.getRPY(roll_out, pitch_out, yaw_out);

    // 航向噪声注入（度 -> 弧度）；roll/pitch 不加噪
    if (noise_enabled) {
        yaw_out += this->noise_rng_.Sample(this->noise_stddev_heading_deg_ * kDegToRad);
    }

    const double heading_deg = WrapTo180(yaw_out * kRadToDeg);
    const double pitch_deg = WrapTo180(pitch_out * kRadToDeg);

    // 仅写 rpy_angle.yaw；roll/pitch 保持默认 0。
    ins_msg.rpy_angle.yaw = -heading_deg;
    ins_msg.rpy_angle.roll = 0.0;
    ins_msg.rpy_angle.pitch = 0.0;

    // gnss_* 直接复用当前地理解算结果。
    ins_msg.gnss_latitude = ins_msg.latitude;
    ins_msg.gnss_longitude = ins_msg.longitude;
    ins_msg.gnss_altitude = ins_msg.altitude;
    ins_msg.gnss_heading = heading_deg;
    ins_msg.gnss_pitch = pitch_deg;

    // 状态值：与Subscriber的检查条件保持一致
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

void INSOutputPubNode::LoadNoiseConfig() {
    const std::string package_share = ament_index_cpp::get_package_share_directory("hps_core");
    const std::string config_path = package_share + "/config/ins_output_pub.yaml";

    YAML::Node root;
    try {
        root = YAML::LoadFile(config_path);
    } catch (const std::exception& e) {
        RCLCPP_WARN(this->get_logger(), "Failed to load %s (%s), noise disabled.",
                    config_path.c_str(), e.what());
        return;
    }

    if (!root["noise"]) {
        RCLCPP_INFO(this->get_logger(), "%s has no noise section, noise disabled.", config_path.c_str());
        return;
    }

    const auto noise = root["noise"];
    std::string mode = noise["mode"] ? noise["mode"].as<std::string>() : "none";
    for (char& ch : mode) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    if (mode == "normal") {
        this->noise_mode_ = "normal";
    } else {
        if (mode != "none") {
            RCLCPP_WARN(this->get_logger(), "Invalid noise.mode=%s, fallback to none.", mode.c_str());
        }
        this->noise_mode_ = "none";
    }

    if (noise["stddev"]) {
        const auto stddev = noise["stddev"];
        const auto load_stddev = [&stddev](const char* key) {
            return stddev[key] ? std::max(0.0, stddev[key].as<double>()) : 0.0;
        };
        this->noise_stddev_x_ = load_stddev("x");
        this->noise_stddev_y_ = load_stddev("y");
        this->noise_stddev_z_ = load_stddev("z");
        this->noise_stddev_vx_ = load_stddev("vx");
        this->noise_stddev_vy_ = load_stddev("vy");
        this->noise_stddev_vz_ = load_stddev("vz");
        this->noise_stddev_heading_deg_ = load_stddev("heading_deg");
    }

    // seed >= 0 时固定播种（噪声序列可复现），否则随机播种
    const int64_t seed = noise["seed"] ? noise["seed"].as<int64_t>() : -1;
    if (seed >= 0) {
        this->noise_rng_ = common::SeedableGaussian(static_cast<uint32_t>(seed));
    }

    RCLCPP_INFO(this->get_logger(),
                "Loaded ins_output_pub noise config: mode=%s, seed=%ld",
                this->noise_mode_.c_str(), seed);
}

} // namespace hps
