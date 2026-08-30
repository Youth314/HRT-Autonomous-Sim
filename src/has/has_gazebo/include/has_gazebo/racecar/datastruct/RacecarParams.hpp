#pragma once

#include <string>

// 车辆参数
struct RacecarParams
{
    double Wheelbase() const
    {
        return cog_to_front_axle + cog_to_rear_axle;
    }

    std::string ToString() const
    {
        return "RacecarParams{cog_to_front_axle=" + std::to_string(cog_to_front_axle) +
               ", cog_to_rear_axle=" + std::to_string(cog_to_rear_axle) +
               ", wheelbase=" + std::to_string(Wheelbase()) +
               ", track_width=" + std::to_string(track_width) +
               ", wheel_radius=" + std::to_string(wheel_radius) +
               ", mass=" + std::to_string(mass) +
               ", yaw_inertia=" + std::to_string(yaw_inertia) +
               ", gravity=" + std::to_string(gravity) +
               ", front_axle_load_ratio=" + std::to_string(front_axle_load_ratio) +
               ", height_COG=" + std::to_string(height_COG) +
               ", max_steering_angle=" + std::to_string(max_steering_angle) +
               ", max_steering_angle_rate=" + std::to_string(max_steering_angle_rate) +
               ", max_steering_angle_acceleration=" + std::to_string(max_steering_angle_acceleration) +
               ", max_wheel_speed=" + std::to_string(max_wheel_speed) +
               ", max_wheel_acceleration=" + std::to_string(max_wheel_acceleration) +
               ", max_wheel_deceleration=" + std::to_string(max_wheel_deceleration) +
               ", aero_drag_coeff=" + std::to_string(aero_drag_coeff) +
               ", aero_downforce_coeff=" + std::to_string(aero_downforce_coeff) +
               ", tire_pacejka_b=" + std::to_string(tire_pacejka_b) +
               ", tire_pacejka_c=" + std::to_string(tire_pacejka_c) +
               ", tire_pacejka_d=" + std::to_string(tire_pacejka_d) +
               ", tire_pacejka_e=" + std::to_string(tire_pacejka_e) +
               ", tire_load_sensitivity=" + std::to_string(tire_load_sensitivity) +
               ", ackermann_steering=" + std::to_string(ackermann_steering) + "}";
    }

    // 以下默认值仅在 SDF 缺少对应键时兜底，运行时实际取值来自
    // has_description/config/racecar.yaml -> xacro -> SDF -> RacecarCorePlugin。
    // 默认值与该配置保持一致，避免漏传一个键时静默变成另一台车的参数。
    double cog_to_front_axle = 0.819; // 质心到前轴距离（m）
    double cog_to_rear_axle = 0.711; // 质心到后轴距离（m）
    double track_width = 1.4; // 轮距（m）
    double wheel_radius = 0.2525; // 轮半径（m）
    double mass = 225.0; // 整车质量（kg）
    // 绕 z 轴转动惯量（kg*m^2）。注意这是被调过的手感值：按几何经验估算
    // m*lF*lR 约为 131，当前值明显偏小，会让偏航响应更灵敏，同时压缩
    // PacejkaFourWheelModel 显式积分的稳定裕度（详见该模型 kMaxSubStep 注释）。
    double yaw_inertia = 31.27;
    double gravity = 9.81; // 重力加速度（m/s^2）
    double front_axle_load_ratio = 0.45; // 前轴法向载荷比例（0~1）。几何隐含值为 lR/L≈0.465，此项会覆盖它
    double height_COG = 0.4; // 质心高度（m）
    double max_steering_angle = 0.4363323129985824; // 最大转向角（rad）
    double max_steering_angle_rate = 0.5; // 最大转向角速度（rad/s）
    double max_steering_angle_acceleration = 10.0; // 最大转向角加速度（rad/s^2）。当前没有任何整车模型使用
    double max_wheel_speed = 120.0; // 最大轮速（rad/s）
    double max_wheel_acceleration = 12.0; // 最大轮加速度（rad/s^2）
    double max_wheel_deceleration = 40.0; // 最大轮减速度（rad/s^2）
    double aero_drag_coeff = 0.5; // 空气阻力系数（N/(m/s)^2）
    double aero_downforce_coeff = 0.0; // 下压力系数（N/(m/s)^2）
    // Pacejka BCDE：目前纵向与侧向共用一套。E 接近 1 时曲线没有明显峰值
    // （峰值滑移量会跑到几个 rad），当前这组的侧向峰值约在 8.2 度、mu 峰值 1.6。
    double tire_pacejka_b = 12.56; // Pacejka B
    double tire_pacejka_c = 1.38; // Pacejka C
    double tire_pacejka_d = 1.60; // Pacejka D
    double tire_pacejka_e = -0.58; // Pacejka E
    // 轮胎载荷敏感性（0~1，0 表示关闭）。真实轮胎的峰值附着系数随法向载荷上升而
    // 下降，这是载荷转移之所以影响操纵特性的根本原因：D_eff = D * (1 - k * (Fz/Fz0 - 1))，
    // Fz0 取静态单轮载荷 m*g/4。k=0 时 D_eff 恒为 D，行为与关闭前完全一致。
    double tire_load_sensitivity = 0.0;
    bool ackermann_steering = false; // 是否启用 Ackermann 左右轮转向几何（false 时左右前轮同转角）
};