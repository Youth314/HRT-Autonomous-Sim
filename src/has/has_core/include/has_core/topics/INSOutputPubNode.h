#pragma once

#include <cstdint>
#include <limits>
#include <string>
#include <mutex>
#include <optional>
#include <vector>

#include "has_core/common/ManagedNode.hpp"
#include <nav_msgs/msg/odometry.hpp>
#include <ins_msgs/msg/ins_output.hpp>
#include <rclcpp/subscription.hpp>

#include "has_core/common/NoiseModel.hpp"
#include "has_core/common/DelayConfig.hpp"
#include "has_core/common/DelayedPublisher.hpp"
#include <yaml-cpp/yaml.h>

namespace has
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
    void PublishFromOdom(const nav_msgs::msg::Odometry::SharedPtr msg);
    ins_msgs::msg::INSOutput BuildINSOutput(const nav_msgs::msg::Odometry::SharedPtr msg,
                                            bool degradation_active);
    // 输出延迟统一入口（正常路径与中断窗口共用）
    void PublishDelayed(const ins_msgs::msg::INSOutput& msg);
    // 时序抖动偏移（s）：timing 段启用时对 release 时刻叠加高斯抖动（±2.2σ 钳制）
    double TimingJitterOffsetS();

    // ins_output_pub.yaml 缓存：构造时一次加载，geodetic/noise/fault_injection/hardware 四段共用
    YAML::Node config_root_;
    bool LoadGeodeticConfig();
    void LoadNoiseConfig(); // 读取噪声配置（ins_output_pub.yaml 的 noise 段）
    bool LoadFaultConfig(); // 读取故障注入配置（ins_output_pub.yaml 的 fault_injection 段）
    void LoadQuantConfig(); // 读取量化配置（ins_output_pub.yaml 的 quantization 段）
    void LoadTimingConfig(); // 读取发布节奏配置（ins_output_pub.yaml 的 timing 段）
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

    // 噪声配置（ins_output_pub.yaml 的 noise 段）
    std::string noise_mode_ = "none"; // 噪声模式（none/ar1；旧 normal 白噪声已并入 ar1）
    // 每帧注入 σ（即 AR(1) 新息 σ_w），参数依据实车 /INSOutput 数据分析：
    // 见 .agents/docs/design/ins-output-data-interface.md 与 /home/youth/HRT/bags/lidar_slam_analysis/report.md
    double noise_stddev_x_ = 0.0; // 位置北噪声（m，odom 系；固定解静止段实测 0.00052）
    double noise_stddev_y_ = 0.0; // 位置东（m，实测 0.00055）
    double noise_stddev_z_ = 0.0; // 高度（m，实测 0.00039）
    double noise_stddev_vx_ = 0.0; // 北速（m/s，静止档实测 0.001；行驶 0.025 见 velocity_bins）
    double noise_stddev_vy_ = 0.0;
    double noise_stddev_vz_ = 0.0;
    double noise_stddev_heading_deg_ = 0.0; // 航向噪声（度，固定解实测 σ_w 0.0003 + τ8s → 偶发跨档）
    double noise_stddev_av_z_dps_ = 0.0; // 航向角速度噪声（deg/s，实测 0.058）
    // AR(1) 相关时间（s；0 = 白噪声），测量来源同 σ
    double noise_tau_x_ = 0.0;
    double noise_tau_y_ = 0.0;
    double noise_tau_z_ = 0.0;
    double noise_tau_vx_ = 0.0;
    double noise_tau_vy_ = 0.0;
    double noise_tau_vz_ = 0.0;
    double noise_tau_heading_deg_ = 0.0;
    double noise_tau_av_z_dps_ = 0.0;
    // 速度噪声分档（按 odom 水平速度选档覆盖 vx/vy/vz 的 σ；空 = 不分档）
    struct VelocityBin
    {
        double max_speed_mps = 0.0;
        double sigma_x = 0.0;
        double sigma_y = 0.0;
        double sigma_z = 0.0;
    };
    std::vector<VelocityBin> velocity_bins_;
    // 由发布周期与相关时间换算 AR(1) 系数：phi = exp(-dt/tau)
    double NoisePhi(double tau_s) const;
    common::SeedableAR1 noise_ar1_x_; // ar1 模式各轴有色噪声采样器
    common::SeedableAR1 noise_ar1_y_;
    common::SeedableAR1 noise_ar1_z_;
    common::SeedableAR1 noise_ar1_vx_;
    common::SeedableAR1 noise_ar1_vy_;
    common::SeedableAR1 noise_ar1_vz_;
    common::SeedableAR1 noise_ar1_heading_;
    common::SeedableAR1 noise_ar1_av_z_;

    // 量化配置（ins_output_pub.yaml 的 quantization 段；模拟 Asensing CAN 15-bit 编码，
    // 0 = 不量化）。合成后作用于最终输出字段。
    double quant_heading_deg_ = 0.0; // rpy 步长（实测 360/2^15 = 0.010986°）
    double quant_angular_velocity_dps_ = 0.0; // 角速度步长（250/2^15 = 0.0076293°/s）
    double quant_velocity_mps_ = 0.0; // 线速度步长（100/2^15 = 0.00305176 m/s）
    double quant_acceleration_mps2_ = 0.0; // 加速度步长（4/2^15 = 0.00012207 m/s²）
    double quant_latitude_deg_ = 0.0; // 纬度步长（1e-7°）
    double quant_longitude_deg_ = 0.0; // 经度步长（1e-7°）
    double quant_altitude_m_ = 0.0; // 高度步长（0.001 m）
    double quant_temperature_c_ = 0.0; // 温度步长（200/2^15 = 0.00610352 ℃）
    double quant_std_deg_ = 0.0; // 姿态标准差步长（0.001°）
    void ApplyQuantization(ins_msgs::msg::INSOutput& msg) const;

    // 发布节奏模拟（ins_output_pub.yaml 的 timing 段；实车 msg 戳精确 10ms，
    // 但到达间隔有 ~2ms 抖动与 0.33% 漏帧，此处模拟漏帧与释放时刻抖动）
    bool timing_enabled_ = false; // 总开关
    double timing_jitter_std_ms_ = 0.0; // 间隔抖动 σ（ms，实测 record 侧 2.0）
    double timing_drop_prob_ = 0.0; // 漏帧概率（实测 0.33%）
    common::SeedableGaussian timing_jitter_rng_; // 间隔抖动采样器
    common::SeedableUniform timing_drop_rng_; // 漏帧判定采样器
    // 时序抖动放行：1ms drain（wall 定时器、sim 时间参考钟）亚周期放行 + 同帧去重
    rclcpp::TimerBase::SharedPtr release_drain_timer_;
    int64_t last_released_stamp_ns_ = std::numeric_limits<int64_t>::min();

    // INS 输出异常事件模型（fault_injection 段，基于实车实测；两事件独立可重叠）：
    // - interruption：输出中断（窗口内停发新帧，等效输出戳停滞；实测 ~170ms/约1.5次每小时）
    // - degradation：状态退化（窗口内 status→16/0/1、位置噪声放大至米级；
    //   实测每 ~9 分钟一次、持续 ~60s；默认关闭——退化期 status≠50 会破坏 lidar_slam
    //   零点标定对恒 50 的硬要求，需要时按场景开启）
    // 实测结论（61 bag/71 万帧）：实车无数值突变与内容冻结（旧 stutter/anomaly 假设
    // 模型已删除），详见 .agents/docs/design/ins-output-data-interface.md。
    bool interruption_enabled_ = false;
    double interruption_duration_s_ = 0.0; // 中断窗口时长（实测 0.17s）
    double interruption_interval_s_ = 0.0; // 平均间隔（均匀 [0, 2*interval] 采样）
    common::SeedableUniform interruption_interval_rng_;

    bool degradation_enabled_ = false;
    double degradation_duration_s_ = 0.0; // 退化窗口时长（实测中位 58s）
    double degradation_interval_s_ = 0.0; // 平均间隔（实测约 9 分钟）
    double degradation_pos_sigma_m_ = 1.0; // 退化期位置噪声（米级，覆盖 pos σ_w）
    common::SeedableUniform degradation_interval_rng_;

    // 事件调度时间轴（rclcpp::Time，以 odom 戳为基准；首个 odom 后进入调度）
    rclcpp::Time first_odom_stamp_; // 首个 odom 时间基准
    bool has_first_odom_stamp_ = false;
    bool interruption_active_ = false;
    rclcpp::Time interruption_start_; // 当前中断窗口的开始时刻
    rclcpp::Time next_interruption_start_; // 下一次中断开始时刻
    bool has_scheduled_interruption_ = false;
    bool degradation_active_ = false;
    rclcpp::Time degradation_start_; // 当前退化窗口的开始时刻
    rclcpp::Time next_degradation_start_; // 下一次退化开始时刻
    bool has_scheduled_degradation_ = false;

    std::mutex odom_mutex_;
    nav_msgs::msg::Odometry::SharedPtr latest_odom_msg_;
    bool has_latest_odom_ = false;
};

} // namespace has
