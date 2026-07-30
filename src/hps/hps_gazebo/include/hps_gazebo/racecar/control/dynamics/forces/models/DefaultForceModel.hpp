#pragma once

#include "hps_gazebo/racecar/control/dynamics/forces/ForceModel.hpp"

#include <cmath>

// 默认整车力矩合成模型：
// - 将四轮局部轮胎力按当前转角转换到车体系；
// - 汇总得到整车车体系总力与偏航力矩；
// - 再转换到世界系输出，供积分器使用。
class DefaultForceModel : public ForceModel
{
public:
    VehicleWrench Compute() override
    {
        const double lF = this->params.cog_to_front_axle;
        const double lR = this->params.cog_to_rear_axle;
        const double halfTrack = 0.5 * this->params.track_width;
        const double cDrag = this->params.aero_drag_coeff;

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

        double fxBodyTotal = 0.0;
        double fyBodyTotal = 0.0;
        double mzTotal = 0.0;

        for(const auto &wheel : wheels)
        {
            const double cs = std::cos(wheel.steer);
            const double ss = std::sin(wheel.steer);

            const double fxBody = cs * wheel.force.longitudinal_force - ss * wheel.force.lateral_force;
            const double fyBody = ss * wheel.force.longitudinal_force + cs * wheel.force.lateral_force;

            fxBodyTotal += fxBody;
            fyBodyTotal += fyBody;
            mzTotal += wheel.x * fyBody - wheel.y * fxBody;
        }

        // 与原模型一致：在车体系纵向加入气动阻力。
        const double yaw = this->dynamics.yaw;
        const double c = std::cos(yaw);
        const double s = std::sin(yaw);
        const double vXBody = c * this->dynamics.x_vel + s * this->dynamics.y_vel;
        const double fDrag = cDrag * vXBody * std::abs(vXBody);
        fxBodyTotal -= fDrag;

        // 低速偏航阻尼：静止时轮胎被横向拖拽产生阻力矩，
        // 消除减速过程中积累的残余横摆角速度。
        // 0.5 m/s 以下按车速线性介入，高速时 Pacejka 自身提供偏航阻尼。
        const double r = this->dynamics.yaw_rate;
        const double lowSpeedFactor = std::max(0.0, 1.0 - std::abs(vXBody) / 0.5);
        const double yawDamping = 1000.0; // N·m·s/rad
        mzTotal -= yawDamping * lowSpeedFactor * r;

        VehicleWrench wrench;
        wrench.force_x = c * fxBodyTotal - s * fyBodyTotal;
        wrench.force_y = s * fxBodyTotal + c * fyBodyTotal;
        wrench.force_z = 0.0;
        wrench.torque_x = 0.0;
        wrench.torque_y = 0.0;
        wrench.torque_z = mzTotal;
        return wrench;
    }
};

