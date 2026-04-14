#pragma once

#include "hps_gazebo/racecar/control/dynamics/DynamicsModel.hpp"

#include <algorithm>
#include <cmath>

class DefaultDynamicsModel : public DynamicsModel
{
public:
    virtual ~DefaultDynamicsModel() = default;

    void Step(double dt) override
    {
        if(dt <= 0.0)
            return;

        // 常量参数：质量、偏航转动惯量、几何尺寸、气动阻力系数
        const double m = std::max(this->params.mass, 1e-6);
        const double iz = std::max(this->params.yaw_inertia, 1e-6);
        const double lF = this->params.cog_to_front_axle;
        const double lR = this->params.cog_to_rear_axle;
        const double halfTrack = 0.5 * this->params.track_width;
        const double cDrag = this->params.aero_drag_coeff;

        // 当前姿态与速度：先把全局速度旋转到车体坐标，便于应用车辆动力学方程
        const double yaw = this->dynamics.yaw;
        const double c = std::cos(yaw);
        const double s = std::sin(yaw);

        const double vXBody = c * this->dynamics.x_vel + s * this->dynamics.y_vel;
        const double vYBody = -s * this->dynamics.x_vel + c * this->dynamics.y_vel;
        const double r = this->dynamics.yaw_rate;

        struct WheelInput
        {
            double x;
            double y;
            double steer;
            TireForce force;
        };

        const WheelInput wheels[4] = {
            {lF, +halfTrack, this->wheelState.front_left.steering_angle, this->tireForces.front_left},
            {lF, -halfTrack, this->wheelState.front_right.steering_angle, this->tireForces.front_right},
            {-lR, +halfTrack, this->wheelState.rear_left.steering_angle, this->tireForces.rear_left},
            {-lR, -halfTrack, this->wheelState.rear_right.steering_angle, this->tireForces.rear_right},
        };

        // 汇总车体坐标下的总力与绕质心偏航力矩
        double fxBodyTotal = 0.0;
        double fyBodyTotal = 0.0;
        double mzTotal = 0.0;

        for(const auto& wheel : wheels)
        {
            const double cs = std::cos(wheel.steer);
            const double ss = std::sin(wheel.steer);

            const double fxBody = cs * wheel.force.longitudinal_force - ss * wheel.force.lateral_force;
            const double fyBody = ss * wheel.force.longitudinal_force + cs * wheel.force.lateral_force;

            fxBodyTotal += fxBody;
            fyBodyTotal += fyBody;
            // 平面刚体力矩：Mz = x*Fy - y*Fx
            mzTotal += wheel.x * fyBody - wheel.y * fxBody;
        }

        // 纵向气动阻力（与速度方向相反）
        const double fDrag = cDrag * vXBody * std::abs(vXBody);
        fxBodyTotal -= fDrag;

        // 车体坐标系动力学方程（含科氏项）
        const double vXDot = r * vYBody + fxBodyTotal / m;
        const double vYDot = -r * vXBody + fyBodyTotal / m;
        const double rDot = mzTotal / iz;

        // 显式欧拉积分更新车体速度与偏航角速度
        double vXNext = vXBody + vXDot * dt;
        double vYNext = vYBody + vYDot * dt;
        double rNext = r + rDot * dt;

        // 将更新后的车体速度变回全局位置导数，再积分位姿
        const double xDot = std::cos(yaw) * vXNext - std::sin(yaw) * vYNext;
        const double yDot = std::sin(yaw) * vXNext + std::cos(yaw) * vYNext;

        this->dynamics.x += xDot * dt;
        this->dynamics.y += yDot * dt;
        this->dynamics.yaw += rNext * dt;

        // 对外保存全局速度与偏航角速度
        this->dynamics.x_vel = std::cos(this->dynamics.yaw) * vXNext - std::sin(this->dynamics.yaw) * vYNext;
        this->dynamics.y_vel = std::sin(this->dynamics.yaw) * vXNext + std::cos(this->dynamics.yaw) * vYNext;
        this->dynamics.yaw_rate = rNext;
    }

};