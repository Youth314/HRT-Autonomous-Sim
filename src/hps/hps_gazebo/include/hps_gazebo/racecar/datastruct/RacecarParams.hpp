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
               ", aero_drag_coeff=" + std::to_string(aero_drag_coeff) +
               ", aero_downforce_coeff=" + std::to_string(aero_downforce_coeff) +
               ", tire_pacejka_b=" + std::to_string(tire_pacejka_b) +
               ", tire_pacejka_c=" + std::to_string(tire_pacejka_c) +
               ", tire_pacejka_d=" + std::to_string(tire_pacejka_d) +
               ", tire_pacejka_e=" + std::to_string(tire_pacejka_e) +
               ", ackermann_steering=" + std::to_string(ackermann_steering) + "}";
    }

    double cog_to_front_axle = 0.819; // 质心到前轴距离（m）
    double cog_to_rear_axle = 0.711; // 质心到后轴距离（m）
    double track_width = 1.4; // 轮距（m）
    double wheel_radius = 0.2525; // 轮半径（m）
    double mass = 140.0; // 整车质量（kg）
    double yaw_inertia = 47.9; // 绕 z 轴转动惯量（kg*m^2）
    double gravity = 9.81; // 重力加速度（m/s^2）
    double front_axle_load_ratio = 0.5; // 前轴法向载荷比例（0~1）
    double height_COG = 0.4; // 质心高度（m）
    double max_steering_angle = 0.394; // 最大转向角（rad）
    double max_steering_angle_rate = 1.0; // 最大转向角速度（rad/s）
    double max_steering_angle_acceleration = 10.0; // 最大转向角加速度（rad/s^2）
    double max_wheel_speed = 47.5; // 最大轮速（rad/s）
    double max_wheel_acceleration = 10.0; // 最大轮加速度（rad/s^2）
    double max_wheel_deceleration = 40.0; // 最大轮减速度（rad/s^2）
    double aero_drag_coeff = 0.5; // 空气阻力系数（N/(m/s)^2）
    double aero_downforce_coeff = 0.0; // 下压力系数（N/(m/s)^2）
    double tire_pacejka_b = 10.0; // Pacejka B
    double tire_pacejka_c = 1.3; // Pacejka C
    double tire_pacejka_d = 1.0; // Pacejka D
    double tire_pacejka_e = 0.97; // Pacejka E
    bool ackermann_steering = false; // 是否启用 Ackermann 左右轮转向几何（false 时左右前轮同转角）
};