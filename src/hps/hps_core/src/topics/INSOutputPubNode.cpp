#include "hps_core/topics/INSOutputPubNode.h"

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

    // 统一按 publish_rate 定时发布（参数经基类声明 + 校验回退）
    publish_rate_hz_ = DeclarePublishRate();
    topic_name_ = DeclareTopicName(topic_name_);

    // ins_output_pub.yaml 一次加载，geodetic/noise/fault_injection 三段共用
    auto config_opt = LoadPackageYaml("hps_core", "ins_output_pub.yaml");
    if (!config_opt) {
        RCLCPP_WARN(this->get_logger(),
                    "ins_output_pub.yaml unavailable, geodetic/noise/fault use defaults.");
    } else {
        config_root_ = *config_opt;
    }

    if (!LoadGeodeticConfig()) {
        RCLCPP_WARN(this->get_logger(), "Failed to load ins_output_pub.yaml, using defaults.");
    }
    LoadNoiseConfig();
    LoadFaultConfig();
    LoadHardwareConfig();

    // 输出延迟配置（ins_output_pub.yaml 的 delay 段，从 config_root_ 解析）
    delay_cfg_ = common::ParseDelayConfig(config_root_);
    delay_pub_.Configure(delay_cfg_.delay_s(), publish_rate_hz_);
    RCLCPP_INFO(this->get_logger(), "Output delay: %s (%.0f ms).",
        delay_cfg_.delay_s() > 0.0 ? "enabled" : "disabled", delay_cfg_.fixed_ms);

    // 创建 Odom 订阅者
    odom_subscription_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/sim/odom", 10, std::bind(&INSOutputPubNode::OnOdom, this, std::placeholders::_1));

    // 创建 INSOutput 发布者
    ins_output_publisher_ = this->create_publisher<ins_msgs::msg::INSOutput>(topic_name_, 10);

    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / static_cast<double>(publish_rate_hz_)));
    publish_timer_ = rclcpp::create_timer(
        this->get_node_base_interface(), this->get_node_timers_interface(),
        this->get_clock(), rclcpp::Duration(period),
        std::bind(&INSOutputPubNode::OnPublishTimer, this));

    RCLCPP_INFO(this->get_logger(),
                "Publishing %s at %d Hz.",
                topic_name_.c_str(),
                publish_rate_hz_);
}

void INSOutputPubNode::OnOdom(const nav_msgs::msg::Odometry::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    if (!has_first_odom_stamp_) {
        first_odom_stamp_ = msg->header.stamp;
        has_first_odom_stamp_ = true;
        RCLCPP_INFO(this->get_logger(), "First odom received, fault injection time base set.");
    }
    latest_odom_msg_ = msg;
    has_latest_odom_ = true;
}

void INSOutputPubNode::OnPublishTimer() {
    nav_msgs::msg::Odometry::SharedPtr odom_msg;
    rclcpp::Time first_odom_stamp;
    bool have_first = false;
    {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        if (!has_latest_odom_) {
            return;
        }
        odom_msg = latest_odom_msg_;
        first_odom_stamp = first_odom_stamp_;
        have_first = has_first_odom_stamp_;
    }

    if (!have_first) {
        return;
    }

    PublishFromOdom(odom_msg, first_odom_stamp);
}

void INSOutputPubNode::PublishFromOdom(const nav_msgs::msg::Odometry::SharedPtr msg,
                                       const rclcpp::Time& first_odom_stamp) {
    // 故障窗口以首个 odom 为时间零点；duration 从 0 起
    const rclcpp::Time current_stamp(msg->header.stamp);
    const double elapsed_s = (current_stamp - first_odom_stamp).seconds();
    const bool stutter_active =
        this->stutter_enabled_ && elapsed_s >= 0.0 && elapsed_s <= this->stutter_duration_s_;
    const bool anomaly_active =
        this->anomaly_enabled_ && elapsed_s >= 0.0 && elapsed_s <= this->anomaly_duration_s_;

    // 异常：到跳变时刻则对本帧注入单帧尖峰，并调度下一次跳变（间隔均匀 [0, 2*interval]）
    bool jump_this_frame = false;
    if (anomaly_active) {
        if (!this->has_scheduled_jump_ || current_stamp >= this->next_jump_stamp_) {
            jump_this_frame = true;
            const double dt =
                this->jump_interval_rng_.SampleRange(0.0, 2.0 * this->anomaly_jump_interval_s_);
            this->next_jump_stamp_ = current_stamp + rclcpp::Duration::from_seconds(dt);
            this->has_scheduled_jump_ = true;
        }
    } else {
        this->has_scheduled_jump_ = false;
    }

    // 卡顿：窗口内输出冻结内容（仅刷新时间戳）
    if (stutter_active) {
        if (!this->stutter_frozen_msg_) {
            this->stutter_frozen_msg_ = BuildINSOutput(msg, jump_this_frame);
            RCLCPP_INFO(this->get_logger(),
                        "INS stutter started, output frozen for %.3f s.",
                        this->stutter_duration_s_);
        }
        auto out = *this->stutter_frozen_msg_;
        out.header.stamp = msg->header.stamp; // 内容冻结，时间戳刷新
        PublishDelayed(out);
        return;
    }

    if (this->stutter_frozen_msg_) {
        this->stutter_frozen_msg_.reset();
        RCLCPP_INFO(this->get_logger(), "INS stutter ended, back to real-time.");
    }

    PublishDelayed(BuildINSOutput(msg, jump_this_frame));
}

void INSOutputPubNode::PublishDelayed(const ins_msgs::msg::INSOutput &msg)
{
    // 输出延迟统一入口：release 以数据源 sim 戳为基准（消息戳 = odom 戳，不改写）；
    // 放行参考钟用节点时钟（use_sim_time 下即 sim 时间，暂停时定时器/时钟同步冻结）。
    const rclcpp::Time ref_stamp(msg.header.stamp);
    const rclcpp::Time release_stamp =
        ref_stamp + rclcpp::Duration::from_seconds(delay_cfg_.delay_s());
    delay_pub_.Push(msg, release_stamp);
    if (const auto* due = delay_pub_.GetDue(this->now()))
    {
        this->ins_output_publisher_->publish(*due);
    }
}

ins_msgs::msg::INSOutput INSOutputPubNode::BuildINSOutput(
    const nav_msgs::msg::Odometry::SharedPtr msg, bool apply_jump) {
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

    // 角速度：按硬件 IMU壳体系（x前、y右、z下）映射，单位 deg/s（Asensing CAN 0x501）
    // ROS Odometry: x forward, y left, z up（rad/s）
    // IMU壳体系: x forward, y right, z down；映射 x->x, y->-y, z->-z，再 rad/s -> deg/s
    ins_msg.angular_velocity.x = msg->twist.twist.angular.x * kRadToDeg;
    ins_msg.angular_velocity.y = -msg->twist.twist.angular.y * kRadToDeg;
    ins_msg.angular_velocity.z = -msg->twist.twist.angular.z * kRadToDeg;

    // 线速度：北东地（NED）导航系（Asensing CAN 0x505）
    // odom 线速度为世界系（与经纬度映射一致：世界x=北、世界y=西、世界z=上）
    ins_msg.liner_velocity.x = linear_vel_x;   // 北向速度
    ins_msg.liner_velocity.y = -linear_vel_y;  // 东向速度
    ins_msg.liner_velocity.z = -linear_vel_z;  // 地向速度

    // x/y 为 0，z 为重力加速度 9.81（静止比力在 z 上系的表现，同硬件 0x500 的 -1g）。
    ins_msg.liner_acceleration.x = 0.0;
    ins_msg.liner_acceleration.y = 0.0;
    ins_msg.liner_acceleration.z = 9.81;

    // 精度统计：速度标准差（0x510 INS_SpdStd）、位置标准差（0x507 INS_Std）
    ins_msg.liner_velocity_accuracy.x = speed_std_north_mps_;
    ins_msg.liner_velocity_accuracy.y = speed_std_east_mps_;
    ins_msg.liner_velocity_accuracy.z = speed_std_down_mps_;
    ins_msg.latitude_accuracy = latitude_accuracy_m_;
    ins_msg.longitude_accuracy = longitude_accuracy_m_;
    ins_msg.altitude_accuracy = altitude_accuracy_m_;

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

    // 姿态标准差（0x513 INS_Std_PitchAndRoll + 0x507 INS_Std_Heading，单位度与 rpy_angle 一致）
    ins_msg.roll_std = roll_std_deg_;
    ins_msg.pitch_std = pitch_std_deg_;
    ins_msg.yaw_std = yaw_std_deg_;

    // 设备状态字段（0x511 内部温度 / 0x506 收星数、差分延时）
    ins_msg.temperature = temperature_celsius_;
    ins_msg.satellite_count = satellite_count_;
    ins_msg.ins_gnss_age = ins_gnss_age_s_;

    // 故障注入：异常跳变（单帧尖峰，只作用本帧，下一帧恢复正常）
    if (apply_jump) {
        // 水平面内随机方向、0~max 随机幅度的位置跳变
        const double jump_angle = this->pos_jump_rng_.SampleRange(0.0, 2.0 * M_PI);
        const double jump_dist = this->pos_jump_rng_.SampleRange(0.0, this->anomaly_pos_jump_max_m_);
        const double north_jump_m = jump_dist * std::cos(jump_angle);
        const double east_jump_m = jump_dist * std::sin(jump_angle);
        const double alt_jump_m = this->alt_jump_rng_.SampleSym(this->anomaly_alt_jump_max_m_);
        const double heading_jump_deg =
            this->heading_jump_rng_.SampleSym(this->anomaly_heading_jump_max_deg_);

        ins_msg.latitude += (north_jump_m / earth_radius_m_) * kRadToDeg;
        if (std::abs(cos_lat) > kMinCosLat) {
            ins_msg.longitude += (east_jump_m / (earth_radius_m_ * cos_lat)) * kRadToDeg;
        }
        ins_msg.altitude += alt_jump_m;

        // 航向跳变同时作用到 gnss_heading 与 rpy_angle.yaw（两者始终为相反数）
        const double new_heading_deg = WrapTo180(heading_deg + heading_jump_deg);
        ins_msg.gnss_heading = new_heading_deg;
        ins_msg.rpy_angle.yaw = -new_heading_deg;

        // 主字段已带跳变，gnss_* 保持一致
        ins_msg.gnss_latitude = ins_msg.latitude;
        ins_msg.gnss_longitude = ins_msg.longitude;
        ins_msg.gnss_altitude = ins_msg.altitude;
    }

    return ins_msg;
}

bool INSOutputPubNode::LoadGeodeticConfig() {
    const YAML::Node root = config_root_;
    if (!root["geodetic"]) {
        RCLCPP_ERROR(this->get_logger(), "ins_output_pub.yaml missing key: geodetic");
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
    const YAML::Node root = config_root_;
    if (!root["noise"]) {
        RCLCPP_INFO(this->get_logger(), "ins_output_pub.yaml has no noise section, noise disabled.");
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

bool INSOutputPubNode::LoadFaultConfig() {
    const YAML::Node root = config_root_;
    if (!root["fault_injection"]) {
        RCLCPP_INFO(this->get_logger(),
                    "ins_output_pub.yaml has no fault_injection section, fault injection disabled.");
        return false;
    }

    const auto fault = root["fault_injection"];

    if (fault["stutter"]) {
        const auto stutter = fault["stutter"];
        this->stutter_enabled_ = stutter["enabled"] ? stutter["enabled"].as<bool>() : false;
        this->stutter_duration_s_ = stutter["duration_s"] ? stutter["duration_s"].as<double>() : 0.0;
        if (this->stutter_enabled_ && this->stutter_duration_s_ <= 0.0) {
            RCLCPP_WARN(this->get_logger(),
                        "Invalid stutter.duration_s=%.3f, stutter disabled.",
                        this->stutter_duration_s_);
            this->stutter_enabled_ = false;
        }
    }

    if (fault["anomaly"]) {
        const auto anomaly = fault["anomaly"];
        this->anomaly_enabled_ = anomaly["enabled"] ? anomaly["enabled"].as<bool>() : false;
        this->anomaly_duration_s_ = anomaly["duration_s"] ? anomaly["duration_s"].as<double>() : 0.0;
        this->anomaly_jump_interval_s_ =
            anomaly["jump_interval_s"] ? anomaly["jump_interval_s"].as<double>() : 0.5;
        this->anomaly_pos_jump_max_m_ =
            anomaly["position_jump_max_m"] ? anomaly["position_jump_max_m"].as<double>() : 0.0;
        this->anomaly_alt_jump_max_m_ =
            anomaly["alt_jump_max_m"] ? anomaly["alt_jump_max_m"].as<double>() : 0.0;
        this->anomaly_heading_jump_max_deg_ =
            anomaly["heading_jump_max_deg"] ? anomaly["heading_jump_max_deg"].as<double>() : 0.0;

        // seed >= 0 时固定播种（跳变序列可复现），否则随机播种
        const int64_t seed = anomaly["seed"] ? anomaly["seed"].as<int64_t>() : -1;
        if (seed >= 0) {
            const uint32_t s = static_cast<uint32_t>(seed);
            this->pos_jump_rng_ = common::SeedableUniform(s);
            this->alt_jump_rng_ = common::SeedableUniform(s + 1);
            this->heading_jump_rng_ = common::SeedableUniform(s + 2);
            this->jump_interval_rng_ = common::SeedableUniform(s + 3);
        }

        if (this->anomaly_enabled_) {
            if (this->anomaly_duration_s_ <= 0.0) {
                RCLCPP_WARN(this->get_logger(),
                            "Invalid anomaly.duration_s=%.3f, anomaly disabled.",
                            this->anomaly_duration_s_);
                this->anomaly_enabled_ = false;
            } else if (this->anomaly_jump_interval_s_ <= 0.0) {
                RCLCPP_WARN(this->get_logger(),
                            "Invalid anomaly.jump_interval_s=%.3f, anomaly disabled.",
                            this->anomaly_jump_interval_s_);
                this->anomaly_enabled_ = false;
            }
        }
    }

    RCLCPP_INFO(this->get_logger(),
                "Loaded fault injection config: stutter=%s(%.3fs), anomaly=%s(%.3fs, interval=%.3fs, "
                "pos_max=%.1fm, alt_max=%.1fm, hdg_max=%.1fdeg)",
                this->stutter_enabled_ ? "on" : "off", this->stutter_duration_s_,
                this->anomaly_enabled_ ? "on" : "off", this->anomaly_duration_s_,
                this->anomaly_jump_interval_s_, this->anomaly_pos_jump_max_m_,
                this->anomaly_alt_jump_max_m_, this->anomaly_heading_jump_max_deg_);
    return true;
}

void INSOutputPubNode::LoadHardwareConfig() {
    const YAML::Node root = config_root_;
    if (!root["hardware"]) {
        RCLCPP_INFO(this->get_logger(),
                    "ins_output_pub.yaml has no hardware section, using defaults.");
        return;
    }

    const auto hardware = root["hardware"];
    const auto load_vector3 = [&hardware](const char* key, double& a, double& b, double& c) {
        if (!hardware[key] || hardware[key].size() != 3) {
            return;
        }
        a = hardware[key][0].as<double>();
        b = hardware[key][1].as<double>();
        c = hardware[key][2].as<double>();
    };

    load_vector3("speed_std_mps", speed_std_north_mps_, speed_std_east_mps_, speed_std_down_mps_);
    load_vector3("position_accuracy_m", latitude_accuracy_m_, longitude_accuracy_m_,
                 altitude_accuracy_m_);
    load_vector3("attitude_std_deg", roll_std_deg_, pitch_std_deg_, yaw_std_deg_);

    if (hardware["temperature_celsius"]) {
        temperature_celsius_ = hardware["temperature_celsius"].as<double>();
    }
    if (hardware["satellite_count"]) {
        const int64_t sat = hardware["satellite_count"].as<int64_t>();
        satellite_count_ = static_cast<uint8_t>(std::clamp<int64_t>(sat, 0, 255));
    }
    if (hardware["gnss_age_s"]) {
        const int64_t age = hardware["gnss_age_s"].as<int64_t>();
        ins_gnss_age_s_ = static_cast<uint8_t>(std::clamp<int64_t>(age, 0, 255));
    }

    RCLCPP_INFO(this->get_logger(),
                "Loaded ins_output_pub hardware config: spd_std=(%.3f,%.3f,%.3f)m/s, "
                "pos_acc=(%.3f,%.3f,%.3f)m, att_std=(%.2f,%.2f,%.2f)deg, temp=%.1fC, "
                "sat=%u, gnss_age=%us",
                speed_std_north_mps_, speed_std_east_mps_, speed_std_down_mps_,
                latitude_accuracy_m_, longitude_accuracy_m_, altitude_accuracy_m_,
                roll_std_deg_, pitch_std_deg_, yaw_std_deg_,
                temperature_celsius_, satellite_count_, ins_gnss_age_s_);
}

} // namespace hps
