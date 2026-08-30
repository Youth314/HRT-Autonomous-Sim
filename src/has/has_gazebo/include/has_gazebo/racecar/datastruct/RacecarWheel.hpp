#pragma once

#include <string>

struct WheelState
{
    std::string ToString() const
    {
        return "RacecarWheel{steering_angle=" + std::to_string(steering_angle) +
               ", wheel_speed=" + std::to_string(wheel_speed) + "}";
    }

    double steering_angle = 0.0; // 转向角（rad）
    double wheel_speed = 0.0; // 轮速（rad/s）
};

struct RacecarWheel
{
    std::string ToString() const
    {
        return "RacecarWheel{front_left=" + front_left.ToString() +
               ", front_right=" + front_right.ToString() +
               ", rear_left=" + rear_left.ToString() +
               ", rear_right=" + rear_right.ToString() + "}";
    }

    WheelState front_left;
    WheelState front_right;
    WheelState rear_left;
    WheelState rear_right;
};

struct TireForce
{
    std::string ToString() const
    {
        return "TireForce{longitudinal_force=" + std::to_string(longitudinal_force) +
               ", lateral_force=" + std::to_string(lateral_force) + "}";
    }

    double longitudinal_force = 0.0; // 纵向力（N）
    double lateral_force = 0.0; // 横向力（N）
};

struct RacecarTire
{
    std::string ToString() const
    {
        return "RacecarTire{front_left=" + front_left.ToString() +
               ", front_right=" + front_right.ToString() +
               ", rear_left=" + rear_left.ToString() +
               ", rear_right=" + rear_right.ToString() + "}";
    }

    TireForce front_left;
    TireForce front_right;
    TireForce rear_left;
    TireForce rear_right;
};
