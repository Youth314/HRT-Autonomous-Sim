#pragma once

#include <string>

struct RacecarDynamics
{
    std::string ToString() const
    {
        return "RacecarDynamics{position=(" + std::to_string(x) + ", " + std::to_string(y) + ", " + std::to_string(z) + ")" +
               ", orientation=(roll=" + std::to_string(roll) + ", pitch=" + std::to_string(pitch) + ", yaw=" + std::to_string(yaw) + ")" +
               ", velocity=(" + std::to_string(x_vel) + ", " + std::to_string(y_vel) + ", " + std::to_string(z_vel) + ")" +
               ", angular_velocity=(roll_rate=" + std::to_string(roll_rate) + ", pitch_rate=" + std::to_string(pitch_rate) + ", yaw_rate=" + std::to_string(yaw_rate) + ")}";
    }

    double x = 0.0; // 位置 x（m）
    double y = 0.0; // 位置 y（m）
    double z = 0.0; // 位置 z（m）
    double roll = 0.0; // 俯仰角（rad）
    double pitch = 0.0; // 横滚角（rad）
    double yaw = 0.0; // 航向角（rad）

    double x_vel = 0.0; // x 方向速度（m/s）
    double y_vel = 0.0; // y 方向速度（m/s）
    double z_vel = 0.0; // z 方向速度（m/s）
    double roll_rate = 0.0; // 俯仰角速度（rad/s）
    double pitch_rate = 0.0; // 横滚角速度（rad/s）
    double yaw_rate = 0.0; // 航向角速度（rad/s）
};