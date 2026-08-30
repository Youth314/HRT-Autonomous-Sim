#pragma once

#include <string>

// 上层控制指令
struct ControlCommand
{
    std::string ToString() const
    {
        return "ControlCommand{linear_velocity=" + std::to_string(linear_velocity) +
               ", steering_angle=" + std::to_string(steering_angle) + "}";
    }

    double linear_velocity = 0.0; // 线速度（m/s）
    double steering_angle = 0.0; // 转向角（rad）

    ControlCommand() = default;
    ControlCommand(double linear_vel, double steering_ang)
        : linear_velocity(linear_vel), steering_angle(steering_ang) {}
};