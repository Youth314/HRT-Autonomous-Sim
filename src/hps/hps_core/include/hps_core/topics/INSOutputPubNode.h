#pragma once

#include <cstdint>
#include <string>
#include <mutex>
#include <optional>

#include "hps_core/common/ManagedNode.hpp"
#include <nav_msgs/msg/odometry.hpp>
#include <ins_msgs/msg/ins_output.hpp>
#include <rclcpp/subscription.hpp>

#include "hps_core/common/NoiseModel.hpp"
#include "hps_core/common/DelayConfig.hpp"
#include "hps_core/common/DelayedPublisher.hpp"
#include <yaml-cpp/yaml.h>

namespace hps
{

class INSOutputPubNode : public common::ManagedNode
{
public:
    INSOutputPubNode();

private:
    // 订阅 Gazebo/sim 发布的 Odom 消息
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
    void OnOdom(const nav_msgs::msg::Odometry::SharedPtr msg);
    void OnPublishTimer();
    void PublishFromOdom(const nav_msgs::msg::Odometry::SharedPtr msg,
                         const rclcpp::Time& first_odom_stamp);
    ins_msgs::msg::INSOutput BuildINSOutput(const nav_msgs::msg::Odometry::SharedPtr msg,
                                            bool apply_jump);
    // 输出延迟统一入口（正常路径与 stutter 冻结路径共用）
    void PublishDelayed(const ins_msgs::msg::INSOutput& msg);

    // ins_output_pub.yaml 缓存：构造时一次加载，geodetic/noise/fault_injection/hardware 四段共用
    YAML::Node config_root_;
    bool LoadGeodeticConfig();
    void LoadNoiseConfig(); // 读取噪声配置（ins_output_pub.yaml 的 noise 段）
    bool LoadFaultConfig(); // 读取故障注入配置（ins_output_pub.yaml 的 fault_injection 段）
    void LoadHardwareConfig(); // 读取硬件模拟参数（ins_output_pub.yaml 的 hardware 段）

    // 发布 INSOutput 消息
    rclcpp::Publisher<ins_msgs::msg::INSOutput>::SharedPtr ins_output_publisher_;
    rclcpp::TimerBase::SharedPtr publish_timer_;

    // 输出延迟（ins_output_pub.yaml 的 delay 段）
    common::DelayConfig delay_cfg_;
    common::DelayedPublisher<ins_msgs::msg::INSOutput> delay_pub_;

    int publish_rate_hz_ = 10; // 发布频率参数
    std::string topic_name_ = "/INSOutput"; // 发布话题名参数

    double reference_latitude_deg_ = 35.0;
    double reference_longitude_deg_ = 122.0;
    double reference_altitude_m_ = 0.0;
    double earth_radius_m_ = 6378137.0;

    // 硬件模拟参数（ins_output_pub.yaml 的 hardware 段，对应 Asensing CAN 协议各报文）
    double speed_std_north_mps_ = 0.03; // 0x510 INS_SpdStd 北向速度标准差
    double speed_std_east_mps_ = 0.03; // 东向速度标准差
    double speed_std_down_mps_ = 0.03; // 地向速度标准差
    double latitude_accuracy_m_ = 0.01; // 0x507 INS_Std 纬度标准差
    double longitude_accuracy_m_ = 0.01; // 经度标准差
    double altitude_accuracy_m_ = 0.02; // 高度标准差
    double roll_std_deg_ = 0.1; // 0x513 INS_Std_PitchAndRoll 横滚标准差（度）
    double pitch_std_deg_ = 0.1; // 俯仰标准差（度）
    double yaw_std_deg_ = 0.15; // 0x507 INS_Std_Heading 航向标准差（度）
    double temperature_celsius_ = 45.0; // 0x511 INS_Temperature 内部温度
    uint8_t satellite_count_ = 15; // 0x506 INS_NumSV 收星数
    uint8_t ins_gnss_age_s_ = 1; // 0x506 INS_Gnss_Age 差分延时

    // 噪声配置
    std::string noise_mode_ = "none"; // 噪声模式（none/normal）
    double noise_stddev_x_ = 0.0; // 位置噪声标准差（m，odom 系）
    double noise_stddev_y_ = 0.0;
    double noise_stddev_z_ = 0.0;
    double noise_stddev_vx_ = 0.0; // 线速度噪声标准差（m/s，odom 系）
    double noise_stddev_vy_ = 0.0;
    double noise_stddev_vz_ = 0.0;
    double noise_stddev_heading_deg_ = 0.0; // 航向噪声标准差（度）
    common::SeedableGaussian noise_rng_; // 噪声采样器（按配置 seed 播种）

    // 故障注入配置（fault_injection 段，两个机制互相独立，默认全关）
    bool stutter_enabled_ = false; // 卡顿开关
    double stutter_duration_s_ = 0.0; // 卡顿持续时长
    std::optional<ins_msgs::msg::INSOutput> stutter_frozen_msg_; // 卡顿窗口内冻结的内容

    bool anomaly_enabled_ = false; // 异常跳变开关
    double anomaly_duration_s_ = 0.0; // 异常窗口时长
    double anomaly_jump_interval_s_ = 0.5; // 跳变平均间隔
    double anomaly_pos_jump_max_m_ = 0.0; // 水平面最大跳变幅度（m）
    double anomaly_alt_jump_max_m_ = 0.0; // 高度最大跳变幅度（m）
    double anomaly_heading_jump_max_deg_ = 0.0; // 航向最大跳变幅度（度）
    common::SeedableUniform pos_jump_rng_; // 水平跳变采样器
    common::SeedableUniform alt_jump_rng_; // 高度跳变采样器
    common::SeedableUniform heading_jump_rng_; // 航向跳变采样器
    common::SeedableUniform jump_interval_rng_; // 跳变间隔采样器

    // 故障注入时间基准与跳变调度（以首个 odom 时间为零点）
    rclcpp::Time first_odom_stamp_; // 首个 odom 时间基准
    bool has_first_odom_stamp_ = false;
    rclcpp::Time next_jump_stamp_; // 下一次跳变时刻
    bool has_scheduled_jump_ = false;

    std::mutex odom_mutex_;
    nav_msgs::msg::Odometry::SharedPtr latest_odom_msg_;
    bool has_latest_odom_ = false;
};

} // namespace hps
