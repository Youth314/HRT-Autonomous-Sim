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
    LoadQuantConfig();
    LoadTimingConfig();
    LoadHardwareConfig();

    // 输出延迟配置（ins_output_pub.yaml 的 delay 段，从 config_root_ 解析）
    delay_cfg_ = common::ParseDelayConfig(config_root_);
    delay_pub_.Configure(delay_cfg_.delay_s(), publish_rate_hz_);
    RCLCPP_INFO(this->get_logger(), "Output delay: %s (%.0f ms).",
        delay_cfg_.delay_s() > 0.0 ? "enabled" : "disabled", delay_cfg_.fixed_ms);

    // 时序抖动（timing 段）：释放时刻需亚周期放行 → 加大缓冲窗（固定延迟 + 2.2σ 抖动）
    // 并挂 1ms 放行定时器（wall 时钟驱动、sim 时间为参考钟，暂停时 now() 冻结不误放）；
    // 同帧防重复发布按 header.stamp 去重。
    if (this->timing_enabled_ && this->timing_jitter_std_ms_ > 0.0)
    {
        const double hold_s = delay_cfg_.delay_s() + 0.001
            + this->timing_jitter_std_ms_ * 2.2 / 1000.0;
        this->delay_pub_.Configure(hold_s, publish_rate_hz_);
        this->release_drain_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(1),
            [this]() {
                const auto* due = this->delay_pub_.GetDue(this->now());
                if (due == nullptr)
                {
                    return;
                }
                const int64_t stamp_ns = due->header.stamp.sec * 1000000000LL
                                       + due->header.stamp.nanosec;
                if (stamp_ns == this->last_released_stamp_ns_)
                {
                    return; // 已放行过（同帧去重）
                }
                this->last_released_stamp_ns_ = stamp_ns;
                this->ins_output_publisher_->publish(*due);
            });
        RCLCPP_INFO(this->get_logger(),
                    "INS timing jitter enabled: release drain timer at 1ms, hold window %.1f ms.",
                    hold_s * 1000.0);
    }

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

    // 发布节奏模拟（timing 段）：漏帧（跳过本帧，到达间隔翻倍）：
    // 实车 msg 戳精确 10ms，但到达间隔有 ~2ms 抖动与 0.33% 漏帧；
    // 间隔抖动由 release 时刻抖动 + 亚周期放行定时器实现（见 PublishDelayed）
    if (this->timing_enabled_ && this->timing_drop_prob_ > 0.0 &&
        this->timing_drop_rng_.SampleRange(0.0, 1.0) < this->timing_drop_prob_) {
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
    // 间隔抖动（timing 段）：模拟实车到达间隔 σ≈2ms 的特征，消息戳保持精确 10ms 不变。
    // - 固定延迟 > 0：release = 源戳 + 延迟 + 抖动（延迟远大于抖动，语义不变）；
    // - 零延迟 + 抖动：release 以"当前时刻"为锚叠加抖动——若锚在源戳上，帧处理时
    //   now() 已越过源戳+抖动，负向抖动会被传输时延吞掉（实测间隔 σ 塌缩）。
    const rclcpp::Time ref_stamp(msg.header.stamp);
    rclcpp::Time release_stamp =
        ref_stamp + rclcpp::Duration::from_seconds(delay_cfg_.delay_s());
    if (this->timing_enabled_ && this->timing_jitter_std_ms_ > 0.0)
    {
        const double jitter_s = TimingJitterOffsetS();
        if (delay_cfg_.delay_s() > 0.0)
        {
            release_stamp += rclcpp::Duration::from_seconds(jitter_s);
        }
        else
        {
            release_stamp = this->now() + rclcpp::Duration::from_seconds(jitter_s);
        }
    }
    delay_pub_.Push(msg, release_stamp);
    // 直通模式（未启用抖动，delay<=0）立即发布；抖动模式由 1ms 放行定时器亚周期放行
    if (this->release_drain_timer_ == nullptr)
    {
        if (const auto* due = delay_pub_.GetDue(this->now()))
        {
            this->ins_output_publisher_->publish(*due);
        }
    }
}

double INSOutputPubNode::TimingJitterOffsetS()
{
    // 无时序抖动（关闭或 σ=0）时恒定 0
    if (!this->timing_enabled_ || this->timing_jitter_std_ms_ <= 0.0)
    {
        return 0.0;
    }
    // 高斯抖动，钳制 ±2.2σ（≈±3.3ms，对应实车 record 侧间隔 P1 6.7ms / P99 13.3ms 的
    // 有界尾部）：相邻帧到达间隔差 ≤ 4.4σ ≈ 6.6ms，>15ms 的"漏帧"间隙主要由
    // drop_frame_probability（实车 0.33%）产生，整体间隔 σ 保持 ~2ms
    const double jitter_ms = this->timing_jitter_rng_.Sample(this->timing_jitter_std_ms_);
    const double clamp_ms = 2.2 * this->timing_jitter_std_ms_;
    return std::clamp(jitter_ms, -clamp_ms, clamp_ms) / 1000.0;
}

ins_msgs::msg::INSOutput INSOutputPubNode::BuildINSOutput(
    const nav_msgs::msg::Odometry::SharedPtr msg, bool apply_jump) {
    ins_msgs::msg::INSOutput ins_msg;

    // frame_id 固定为 base_link，时间戳沿用仿真侧时间。
    ins_msg.header.stamp = msg->header.stamp;
    ins_msg.header.frame_id = "base_link";

    // 获取位置和姿态信息（ar1 模式对 odom 源量注入 AR(1) 有色噪声；none 模式无噪声）。
    // 实车输出为组合导航滤波后的有色噪声（时间相关），参数依据
    // /home/youth/HRT/bags/lidar_slam_analysis/report.md 实测（固定解静止段加权值）。
    const bool noise_ar1 = (this->noise_mode_ == "ar1");
    double n_x = 0.0, n_y = 0.0, n_z = 0.0, n_vx = 0.0, n_vy = 0.0, n_vz = 0.0;
    if (noise_ar1) {
        // 速度噪声按 odom 水平速度选档（GNSS 速度噪声随速度增大，实测三档）
        const double speed_h =
            std::hypot(msg->twist.twist.linear.x, msg->twist.twist.linear.y);
        double sx = this->noise_stddev_vx_;
        double sy = this->noise_stddev_vy_;
        double sz = this->noise_stddev_vz_;
        for (const auto& bin : this->velocity_bins_) {
            if (speed_h <= bin.max_speed_mps) {
                sx = bin.sigma_x;
                sy = bin.sigma_y;
                sz = bin.sigma_z;
                break;
            }
        }
        this->noise_ar1_vx_.Configure(this->NoisePhi(this->noise_tau_vx_), sx);
        this->noise_ar1_vy_.Configure(this->NoisePhi(this->noise_tau_vy_), sy);
        this->noise_ar1_vz_.Configure(this->NoisePhi(this->noise_tau_vz_), sz);
        n_x = this->noise_ar1_x_.Sample();
        n_y = this->noise_ar1_y_.Sample();
        n_z = this->noise_ar1_z_.Sample();
        n_vx = this->noise_ar1_vx_.Sample();
        n_vy = this->noise_ar1_vy_.Sample();
        n_vz = this->noise_ar1_vz_.Sample();
    }
    const double odom_x = msg->pose.pose.position.x + n_x;
    const double odom_y = msg->pose.pose.position.y + n_y;
    const double odom_z = msg->pose.pose.position.z + n_z;
    const double linear_vel_x = msg->twist.twist.linear.x + n_vx;
    const double linear_vel_y = msg->twist.twist.linear.y + n_vy;
    const double linear_vel_z = msg->twist.twist.linear.z + n_vz;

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
    // 航向角速度 z 叠加传感器噪声（实测固定解静止白 σ≈0.058°/s，近白噪声）；
    // x/y（横滚/俯仰角速度）不加噪：/sim/odom 无源，平坦赛道下与硬件一致（已知边界）
    ins_msg.angular_velocity.x = msg->twist.twist.angular.x * kRadToDeg;
    ins_msg.angular_velocity.y = -msg->twist.twist.angular.y * kRadToDeg;
    ins_msg.angular_velocity.z = -msg->twist.twist.angular.z * kRadToDeg;
    if (noise_ar1) {
        ins_msg.angular_velocity.z += this->noise_ar1_av_z_.Sample();
    }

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

    // 航向噪声注入（ar1 采样器已按弧度配置：σ_w = stddev_deg * deg2rad）；
    // roll/pitch 不加噪（实车固定解静止航向白噪声 σ≈0.002~0.013°，默认 0.01°）
    if (noise_ar1) {
        yaw_out += this->noise_ar1_heading_.Sample();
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

    // 量化：模拟 Asensing CAN 15-bit 编码分辨率（合成后对最终输出字段量化，0 步长 = 不量化）
    ApplyQuantization(ins_msg);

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
    if (mode == "ar1") {
        this->noise_mode_ = "ar1";
    } else {
        // 兼容旧配置：normal（高斯白噪声）已并入 ar1（φ=0 即白噪声），不再单独支持
        if (mode != "none") {
            RCLCPP_WARN(this->get_logger(),
                        "Invalid noise.mode=%s (none/ar1 supported, normal merged into ar1), "
                        "fallback to none.", mode.c_str());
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
        this->noise_stddev_av_z_dps_ = load_stddev("av_z_dps");
    }

    // AR(1) 相关时间（秒）；0/缺省 = 白噪声
    if (noise["ar1"] && noise["ar1"]["tau_s"]) {
        const auto tau = noise["ar1"]["tau_s"];
        const auto load_tau = [&tau](const char* key) {
            return tau[key] ? std::max(0.0, tau[key].as<double>()) : 0.0;
        };
        this->noise_tau_x_ = load_tau("x");
        this->noise_tau_y_ = load_tau("y");
        this->noise_tau_z_ = load_tau("z");
        this->noise_tau_vx_ = load_tau("vx");
        this->noise_tau_vy_ = load_tau("vy");
        this->noise_tau_vz_ = load_tau("vz");
        this->noise_tau_heading_deg_ = load_tau("heading_deg");
        this->noise_tau_av_z_dps_ = load_tau("av_z_dps");
    }

    // 速度噪声分档（按 odom 水平速度选档覆盖 vx/vy/vz 的 σ；实测静止/低速/行驶三档）
    this->velocity_bins_.clear();
    if (noise["velocity_bins"] && noise["velocity_bins"].IsSequence()) {
        for (const auto& bin : noise["velocity_bins"]) {
            if (!bin["max_speed"]) {
                continue;
            }
            VelocityBin b;
            b.max_speed_mps = std::max(0.0, bin["max_speed"].as<double>());
            b.sigma_x = bin["x"] ? std::max(0.0, bin["x"].as<double>()) : 0.0;
            b.sigma_y = bin["y"] ? std::max(0.0, bin["y"].as<double>()) : 0.0;
            b.sigma_z = bin["z"] ? std::max(0.0, bin["z"].as<double>()) : 0.0;
            this->velocity_bins_.push_back(b);
        }
        std::sort(this->velocity_bins_.begin(), this->velocity_bins_.end(),
                  [](const VelocityBin& a, const VelocityBin& b) {
                      return a.max_speed_mps < b.max_speed_mps;
                  });
    }

    // seed >= 0 时固定播种（噪声序列可复现）；AR1 各轴用 seed..seed+7 派生流
    const int64_t seed = noise["seed"] ? noise["seed"].as<int64_t>() : -1;
    if (seed >= 0) {
        const uint32_t s = static_cast<uint32_t>(seed);
        this->noise_ar1_x_ = common::SeedableAR1(s);
        this->noise_ar1_y_ = common::SeedableAR1(s + 1);
        this->noise_ar1_z_ = common::SeedableAR1(s + 2);
        this->noise_ar1_vx_ = common::SeedableAR1(s + 3);
        this->noise_ar1_vy_ = common::SeedableAR1(s + 4);
        this->noise_ar1_vz_ = common::SeedableAR1(s + 5);
        this->noise_ar1_heading_ = common::SeedableAR1(s + 6);
        this->noise_ar1_av_z_ = common::SeedableAR1(s + 7);
    }

    // AR(1) 采样器初始配置（速度分量按帧切换 σ，phi 不变，见 BuildINSOutput）
    this->noise_ar1_x_.Configure(this->NoisePhi(this->noise_tau_x_), this->noise_stddev_x_);
    this->noise_ar1_y_.Configure(this->NoisePhi(this->noise_tau_y_), this->noise_stddev_y_);
    this->noise_ar1_z_.Configure(this->NoisePhi(this->noise_tau_z_), this->noise_stddev_z_);
    this->noise_ar1_vx_.Configure(this->NoisePhi(this->noise_tau_vx_), this->noise_stddev_vx_);
    this->noise_ar1_vy_.Configure(this->NoisePhi(this->noise_tau_vy_), this->noise_stddev_vy_);
    this->noise_ar1_vz_.Configure(this->NoisePhi(this->noise_tau_vz_), this->noise_stddev_vz_);
    this->noise_ar1_heading_.Configure(this->NoisePhi(this->noise_tau_heading_deg_),
                                       this->noise_stddev_heading_deg_ * kDegToRad);
    this->noise_ar1_av_z_.Configure(this->NoisePhi(this->noise_tau_av_z_dps_),
                                    this->noise_stddev_av_z_dps_);

    RCLCPP_INFO(this->get_logger(),
                "Loaded ins_output_pub noise config: mode=%s, seed=%ld, "
                "sigma=(%.4g,%.4g,%.4g)m (%.4g,%.4g,%.4g)m/s hdg=%.4gdeg avz=%.4gdps, "
                "tau=(%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f)s, velocity_bins=%zu",
                this->noise_mode_.c_str(), seed,
                this->noise_stddev_x_, this->noise_stddev_y_, this->noise_stddev_z_,
                this->noise_stddev_vx_, this->noise_stddev_vy_, this->noise_stddev_vz_,
                this->noise_stddev_heading_deg_, this->noise_stddev_av_z_dps_,
                this->noise_tau_x_, this->noise_tau_y_, this->noise_tau_z_,
                this->noise_tau_vx_, this->noise_tau_vy_, this->noise_tau_vz_,
                this->noise_tau_heading_deg_, this->noise_tau_av_z_dps_,
                this->velocity_bins_.size());
}

double INSOutputPubNode::NoisePhi(double tau_s) const {
    // AR(1) 系数：phi = exp(-dt/tau)；tau<=0 视为白噪声（phi=0）
    if (tau_s <= 0.0) {
        return 0.0;
    }
    const double dt = 1.0 / static_cast<double>(this->publish_rate_hz_);
    return std::exp(-dt / tau_s);
}

void INSOutputPubNode::LoadQuantConfig() {
    const YAML::Node root = config_root_;
    if (!root["quantization"]) {
        RCLCPP_INFO(this->get_logger(),
                    "ins_output_pub.yaml has no quantization section, quantization disabled.");
        return;
    }
    const auto q = root["quantization"];
    const auto load_q = [&q](const char* key) {
        return q[key] ? std::max(0.0, q[key].as<double>()) : 0.0;
    };
    this->quant_heading_deg_ = load_q("heading_deg");
    this->quant_angular_velocity_dps_ = load_q("angular_velocity_dps");
    this->quant_velocity_mps_ = load_q("velocity_mps");
    this->quant_acceleration_mps2_ = load_q("acceleration_mps2");
    this->quant_latitude_deg_ = load_q("latitude_deg");
    this->quant_longitude_deg_ = load_q("longitude_deg");
    this->quant_altitude_m_ = load_q("altitude_m");
    this->quant_temperature_c_ = load_q("temperature_c");
    this->quant_std_deg_ = load_q("std_deg");
    RCLCPP_INFO(this->get_logger(),
                "Loaded ins_output_pub quantization config: hdg=%.6gdeg av=%.6gdps "
                "vel=%.6gmps acc=%.6gmps2 latlon=%.2gdeg alt=%.4gm temp=%.6gC std=%.4gdeg",
                this->quant_heading_deg_, this->quant_angular_velocity_dps_,
                this->quant_velocity_mps_, this->quant_acceleration_mps2_,
                this->quant_latitude_deg_, this->quant_altitude_m_,
                this->quant_temperature_c_, this->quant_std_deg_);
}

namespace {
// 按步长最近量化；step <= 0 表示不量化（恒等）
double QuantizeValue(double value, double step)
{
    if (step <= 0.0) {
        return value;
    }
    return std::round(value / step) * step;
}
} // namespace

void INSOutputPubNode::ApplyQuantization(ins_msgs::msg::INSOutput& msg) const {
    // 模拟 Asensing CAN 编码分辨率，对合成后最终输出字段量化（键值为 0 的字段跳过）
    msg.rpy_angle.roll = QuantizeValue(msg.rpy_angle.roll, this->quant_heading_deg_);
    msg.rpy_angle.pitch = QuantizeValue(msg.rpy_angle.pitch, this->quant_heading_deg_);
    msg.rpy_angle.yaw = QuantizeValue(msg.rpy_angle.yaw, this->quant_heading_deg_);
    msg.angular_velocity.x =
        QuantizeValue(msg.angular_velocity.x, this->quant_angular_velocity_dps_);
    msg.angular_velocity.y =
        QuantizeValue(msg.angular_velocity.y, this->quant_angular_velocity_dps_);
    msg.angular_velocity.z =
        QuantizeValue(msg.angular_velocity.z, this->quant_angular_velocity_dps_);
    msg.liner_velocity.x = QuantizeValue(msg.liner_velocity.x, this->quant_velocity_mps_);
    msg.liner_velocity.y = QuantizeValue(msg.liner_velocity.y, this->quant_velocity_mps_);
    msg.liner_velocity.z = QuantizeValue(msg.liner_velocity.z, this->quant_velocity_mps_);
    msg.liner_acceleration.x =
        QuantizeValue(msg.liner_acceleration.x, this->quant_acceleration_mps2_);
    msg.liner_acceleration.y =
        QuantizeValue(msg.liner_acceleration.y, this->quant_acceleration_mps2_);
    msg.liner_acceleration.z =
        QuantizeValue(msg.liner_acceleration.z, this->quant_acceleration_mps2_);
    msg.latitude = QuantizeValue(msg.latitude, this->quant_latitude_deg_);
    msg.longitude = QuantizeValue(msg.longitude, this->quant_longitude_deg_);
    msg.altitude = QuantizeValue(msg.altitude, this->quant_altitude_m_);
    msg.gnss_latitude = QuantizeValue(msg.gnss_latitude, this->quant_latitude_deg_);
    msg.gnss_longitude = QuantizeValue(msg.gnss_longitude, this->quant_longitude_deg_);
    msg.gnss_altitude = QuantizeValue(msg.gnss_altitude, this->quant_altitude_m_);
    msg.temperature = QuantizeValue(msg.temperature, this->quant_temperature_c_);
    msg.roll_std = QuantizeValue(msg.roll_std, this->quant_std_deg_);
    msg.pitch_std = QuantizeValue(msg.pitch_std, this->quant_std_deg_);
    msg.yaw_std = QuantizeValue(msg.yaw_std, this->quant_std_deg_);
}

void INSOutputPubNode::LoadTimingConfig() {
    const YAML::Node root = config_root_;
    if (!root["timing"]) {
        RCLCPP_INFO(this->get_logger(),
                    "ins_output_pub.yaml has no timing section, publish pacing disabled.");
        return;
    }
    const auto timing = root["timing"];
    this->timing_enabled_ = timing["enabled"] ? timing["enabled"].as<bool>() : false;
    this->timing_jitter_std_ms_ =
        timing["jitter_std_ms"] ? std::max(0.0, timing["jitter_std_ms"].as<double>()) : 0.0;
    this->timing_drop_prob_ = timing["drop_frame_probability"]
        ? std::clamp(timing["drop_frame_probability"].as<double>(), 0.0, 1.0) : 0.0;
    const int64_t seed = timing["seed"] ? timing["seed"].as<int64_t>() : -1;
    if (seed >= 0) {
        const uint32_t s = static_cast<uint32_t>(seed);
        this->timing_jitter_rng_ = common::SeedableGaussian(s);
        this->timing_drop_rng_ = common::SeedableUniform(s + 1);
    }
    RCLCPP_INFO(this->get_logger(),
                "Loaded ins_output_pub timing config: enabled=%s, "
                "jitter_std=%.3fms, drop_prob=%.4f",
                this->timing_enabled_ ? "true" : "false",
                this->timing_jitter_std_ms_, this->timing_drop_prob_);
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
