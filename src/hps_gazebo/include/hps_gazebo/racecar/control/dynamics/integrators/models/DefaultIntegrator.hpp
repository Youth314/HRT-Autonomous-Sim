#pragma once

#include "hps_gazebo/racecar/control/dynamics/integrators/Integrator.hpp"

#include <algorithm>
#include <cmath>

// 默认积分器：使用显式欧拉进行平面刚体积分。
class DefaultIntegrator : public Integrator
{
public:
    void Integrate(double dt, const VehicleWrench &wrench) override
    {
        if(dt <= 0.0)
            return;

        const double m = std::max(this->params.mass, 1e-6);
        const double iz = std::max(this->params.yaw_inertia, 1e-6);

        const double yaw = this->dynamics.yaw;
        const double c = std::cos(yaw);
        const double s = std::sin(yaw);

        const double vXBody = c * this->dynamics.x_vel + s * this->dynamics.y_vel;
        const double vYBody = -s * this->dynamics.x_vel + c * this->dynamics.y_vel;
        const double r = this->dynamics.yaw_rate;

        // 世界系总力转回车体系，供平面动力学方程使用。
        const double fxBodyTotal = c * wrench.force_x + s * wrench.force_y;
        const double fyBodyTotal = -s * wrench.force_x + c * wrench.force_y;
        const double mzTotal = wrench.torque_z;

        const double vXDot = r * vYBody + fxBodyTotal / m;
        const double vYDot = -r * vXBody + fyBodyTotal / m;
        const double rDot = mzTotal / iz;

        const double vXNext = vXBody + vXDot * dt;
        const double vYNext = vYBody + vYDot * dt;
        const double rNext = r + rDot * dt;

        const double xDot = std::cos(yaw) * vXNext - std::sin(yaw) * vYNext;
        const double yDot = std::sin(yaw) * vXNext + std::cos(yaw) * vYNext;

        this->dynamics.x += xDot * dt;
        this->dynamics.y += yDot * dt;
        this->dynamics.yaw += rNext * dt;

        this->dynamics.x_vel = std::cos(this->dynamics.yaw) * vXNext - std::sin(this->dynamics.yaw) * vYNext;
        this->dynamics.y_vel = std::sin(this->dynamics.yaw) * vXNext + std::cos(this->dynamics.yaw) * vYNext;
        this->dynamics.yaw_rate = rNext;
    }
};

