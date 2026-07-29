#pragma once

#include "hps_gazebo/racecar/control/executors/ExecutorModel.hpp"

#include <algorithm>
#include <cmath>

class ArchermannExecutorModel : public ExecutorModel
{
public:
    virtual ~ArchermannExecutorModel() = default;

    void OnStep(double dt) override
    {
        if(dt <= 0.0)
            return;

        // 提取参数
        const double maxSteeringAngle = this->params.max_steering_angle;
        const double maxSteeringRate = this->params.max_steering_angle_rate;
        const double wheelRadius = this->params.wheel_radius;
        const double maxWheelSpeed = this->params.max_wheel_speed;
        const double maxWheelAccel = this->params.max_wheel_acceleration;
        const double wheelbase = this->params.Wheelbase();
        const double trackWidth = this->params.track_width;

        // 1) 方向执行器：目标转角限幅 + 角速度限幅
        const double targetSteer = std::clamp(
            this->controlCmd.steering_angle,
            -maxSteeringAngle,
            maxSteeringAngle);

        const double currentSteer = 
            (this->wheelState.front_left.steering_angle + this->wheelState.front_right.steering_angle) / 2.0;
        const double steerDelta = targetSteer - currentSteer;
        const double maxSteerStep = maxSteeringRate * dt;
        const double nextSteer = currentSteer + std::clamp(steerDelta, -maxSteerStep, maxSteerStep);

        // 根据 Ackermann 几何计算左右前轮转角
        // δ_left  = atan(wb / (R - tw/2))
        // δ_right = atan(wb / (R + tw/2))
        // 其中 R 为转向半径，通过 nextSteer 反解得出
        const double nextSteerLeft = calculateAckermannAngle(nextSteer, wheelbase, trackWidth, true);
        const double nextSteerRight = calculateAckermannAngle(nextSteer, wheelbase, trackWidth, false);

        // 写入下一个转角（前轮左右不同，后轮不转）
        this->wheelState.front_left.steering_angle = nextSteerLeft;
        this->wheelState.front_right.steering_angle = nextSteerRight;
        this->wheelState.rear_left.steering_angle = 0.0;
        this->wheelState.rear_right.steering_angle = 0.0;

        // 2) 纵向执行器：线速度指令转轮速 + 加减速度限幅
        const double targetWheelSpeed = std::clamp(
            this->controlCmd.linear_velocity / wheelRadius,
            -maxWheelSpeed,
            maxWheelSpeed);

        const double currentWheelSpeed = this->wheelState.rear_left.wheel_speed;
        const double speedDelta = targetWheelSpeed - currentWheelSpeed;
        const double maxWheelStep = maxWheelAccel * dt;
        const double nextWheelSpeed = currentWheelSpeed + std::clamp(speedDelta, -maxWheelStep, maxWheelStep);

        // 写入下一个轮速（四轮同速）
        this->wheelState.front_left.wheel_speed = nextWheelSpeed;
        this->wheelState.front_right.wheel_speed = nextWheelSpeed;
        this->wheelState.rear_left.wheel_speed = nextWheelSpeed;
        this->wheelState.rear_right.wheel_speed = nextWheelSpeed;
    }

private:
    // 根据平均转向角和 Ackermann 几何计算单个轮的转角
    // 标准 Ackermann 公式：左轮 δL = atan(L / (R - tw/2)), 右轮 δR = atan(L / (R + tw/2))
    // isLeft: true 为左轮，false 为右轮
    double calculateAckermannAngle(double avgSteer, double wheelbase, double trackWidth, bool isLeft) const
    {
        // 直行判断
        if(std::abs(avgSteer) < 1e-6)
            return 0.0;

        // 根据平均转向角反解转向半径
        // 使用 tan 的倒数公式以提高数值稳定性：1/tan(θ) = cot(θ)
        // R = wheelbase / tan(avgSteer) = wheelbase * cot(avgSteer)
        double absAvgSteer = std::abs(avgSteer);
        double cot_avgSteer = 1.0 / std::tan(absAvgSteer);  // cot(avgSteer)
        double radius = wheelbase * cot_avgSteer;

        // 符号：根据平均转向角的符号决定转向半径的符号
        if(avgSteer < 0.0)
            radius = -radius;

        // Ackermann 几何：计算左右轮的转向半径
        double trackOffset = trackWidth / 2.0;
        double radiusAtWheel;
        if(isLeft)
            radiusAtWheel = radius - trackOffset;  // 左轮转向半径（内轮，更小）
        else
            radiusAtWheel = radius + trackOffset;  // 右轮转向半径（外轮，更大）

        // 防止数值异常：当转向半径过小或接近0时的保护
        if(std::abs(radiusAtWheel) < 0.1)  // radiusAtWheel 太小时
            return avgSteer;  // 直接返回平均转角作为近似

        // 计算实际转角：δ = atan(L / R)
        double steerAngle = std::atan2(wheelbase, radiusAtWheel);
        
        return steerAngle;
    }
};