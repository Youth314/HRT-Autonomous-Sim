#pragma once

#include <cstdint>
#include <string>

// 命令模式：决定模型纵向执行器走哪条分支。
// kDrive —— 正常驾驶命令：目标线速度，加速/减速由模型按当前速度与目标速度差自动决定；
// kBrake —— 制动命令：目标速度恒为 0，减速度上限取 brake_deceleration（紧急制动通道）。
enum class CommandMode : std::uint8_t
{
    kDrive = 0,
    kBrake = 1,
};

// 上层控制指令
struct ControlCommand
{
    std::string ToString() const
    {
        return "ControlCommand{linear_velocity=" + std::to_string(linear_velocity) +
               ", steering_angle=" + std::to_string(steering_angle) +
               ", mode=" + (mode == CommandMode::kBrake ? "BRAKE" : "DRIVE") +
               ", brake_deceleration=" + std::to_string(brake_deceleration) + "}";
    }

    double linear_velocity = 0.0; // 线速度（m/s）
    double steering_angle = 0.0; // 转向角（rad）
    double brake_deceleration = 0.0; // 制动减速度（m/s²），仅 kBrake 模式生效
    CommandMode mode = CommandMode::kDrive; // 命令模式（纵向执行器分支选择）

    ControlCommand() = default;
    ControlCommand(double linear_vel, double steering_ang)
        : linear_velocity(linear_vel), steering_angle(steering_ang) {}
};