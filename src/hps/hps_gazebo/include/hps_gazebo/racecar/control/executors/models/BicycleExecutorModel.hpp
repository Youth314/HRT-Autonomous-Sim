#pragma once

#include "hps_gazebo/racecar/control/executors/ExecutorModel.hpp"

#include <algorithm>
#include <cmath>

class BicycleExecutorModel : public ExecutorModel
{
public:
    virtual ~BicycleExecutorModel() = default;

    void OnStep(double dt) override
    {
        if(dt <= 0.0)
            return;

        // 提取参数
        const double maxSteeringAngle = this->params.max_steering_angle;
        const double maxSteeringRate = this->params.max_steering_angle_rate;
        const double wheelRadius = this->params.wheel_radius;
        const double maxWheelSpeed = this->params.max_wheel_speed;

        // 1) 方向执行器：目标转角限幅 + 角速度限幅
        const double targetSteer = std::clamp(
            this->controlCmd.steering_angle,
            -maxSteeringAngle,
            maxSteeringAngle);

        const double currentSteer = this->wheelState.front_left.steering_angle;
        const double steerDelta = targetSteer - currentSteer;
        const double maxSteerStep = maxSteeringRate * dt;
        const double nextSteer = currentSteer + std::clamp(steerDelta, -maxSteerStep, maxSteerStep);

        // 写入下一个转角（前轮同转向，后轮不转）
        this->wheelState.front_left.steering_angle = nextSteer;
        this->wheelState.front_right.steering_angle = nextSteer;
        this->wheelState.rear_left.steering_angle = 0.0;
        this->wheelState.rear_right.steering_angle = 0.0;

        // 2) 纵向执行器：线速度指令转轮速 + 加减速度限幅（分正反向）
        const double targetWheelSpeed = std::clamp(
            this->controlCmd.linear_velocity / wheelRadius,
            -maxWheelSpeed,
            maxWheelSpeed);

        const double currentWheelSpeed = this->wheelState.rear_left.wheel_speed;
        const double speedDelta = targetWheelSpeed - currentWheelSpeed;
        const double maxWheelAccelStep = this->params.max_wheel_acceleration * dt;
        const double maxWheelDecelStep = this->params.max_wheel_deceleration * dt;
        const double maxWheelStep = speedDelta >= 0.0 ? maxWheelAccelStep : maxWheelDecelStep;
        const double nextWheelSpeed = currentWheelSpeed + std::clamp(speedDelta, -maxWheelStep, maxWheelStep);

        // 写入下一个轮速（四轮同速）
        this->wheelState.front_left.wheel_speed = nextWheelSpeed;
        this->wheelState.front_right.wheel_speed = nextWheelSpeed;
        this->wheelState.rear_left.wheel_speed = nextWheelSpeed;
        this->wheelState.rear_right.wheel_speed = nextWheelSpeed;
    }
};