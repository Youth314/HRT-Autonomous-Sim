#pragma once

#include <algorithm>
#include <cmath>

#include "hps_gazebo/racecar/control/tires/TireModel.hpp"

class DefaultTireModel : public TireModel
{
public:
    virtual ~DefaultTireModel() = default;

    void Step(double dt) override
    {
        if(dt <= 0.0)
            return;

        // ============================================================================
        // Part 1: 取 Pacejka 参数 (从 RacecarParams 读取常数)
        // ============================================================================
        const double B = this->params.tire_pacejka_b;
        const double C = this->params.tire_pacejka_c;
        const double D = this->params.tire_pacejka_d;
        const double E = this->params.tire_pacejka_e;

        // Pacejka Magic Formula：计算滑移角/滑移率对应的附着系数 mu
        const auto pacejkaMu = [B, C, D, E](double slip) {
            return D * std::sin(C * std::atan(B * (1.0 - E) * slip + E * std::atan(B * slip)));
        };

        // ============================================================================
        // Part 2: 取 Pacejka 变量 (从车辆动力学状态提取滑移角、滑移率等)
        // ============================================================================
        // 车辆物理参数
        const double m = std::max(this->params.mass, 1e-6);
        const double g = this->params.gravity;
        const double lF = this->params.cog_to_front_axle;
        const double lR = this->params.cog_to_rear_axle;
        const double wheelRadius = std::max(this->params.wheel_radius, 1e-6);

        // 全局坐标系 -> 车体坐标系变换
        const double yaw = this->dynamics.yaw;
        const double c = std::cos(yaw);
        const double s = std::sin(yaw);
        const double vXBody = c * this->dynamics.x_vel + s * this->dynamics.y_vel;
        const double vYBody = -s * this->dynamics.x_vel + c * this->dynamics.y_vel;
        const double r = this->dynamics.yaw_rate;

        // 基础法向载荷（重力 + 下压力）
        const double fDown = this->params.aero_downforce_coeff * vXBody * vXBody;
        const double fzTotal = m * g + fDown;
        const double frontRatio = std::clamp(this->params.front_axle_load_ratio, 0.0, 1.0);
        const double fzFrontAxleTotal = frontRatio * fzTotal;
        const double fzRearAxleTotal = (1.0 - frontRatio) * fzTotal;

        // 低速保护（0.1 m/s 以下才箝位，避免低速时持续的伪侧向力）
        const double vXSafe = std::max(0.1, std::abs(vXBody));
        const double eps = 1e-3;

        // 低速侧向力压制因子：静止时轮胎滑移角模型不适用，
        // 转向不会产生侧向力，0.5 m/s 以上恢复正常。
        const double lateralSpeedScale = std::min(1.0, std::abs(vXBody) / 0.5);

        // 纵向加速度（用于载荷转移），从前一步速度差分获得
        double ax = 0.0;
        if (this->vXBodyInitialized_) {
            ax = (vXBody - this->prevVXBody_) / std::max(dt, 1e-6);
        }
        this->prevVXBody_ = vXBody;
        this->vXBodyInitialized_ = true;

        // 各轮的转向角和轮速
        const double steerFL = this->wheelState.front_left.steering_angle;
        const double steerFR = this->wheelState.front_right.steering_angle;
        const double wheelSpeedFL = this->wheelState.front_left.wheel_speed;
        const double wheelSpeedFR = this->wheelState.front_right.wheel_speed;
        const double wheelSpeedRL = this->wheelState.rear_left.wheel_speed;
        const double wheelSpeedRR = this->wheelState.rear_right.wheel_speed;

        // 摩擦圆限幔函数
        const auto clampFrictionCircle = [](double fx, double fy, double limit) {
            const double mag = std::hypot(fx, fy);
            if(mag <= limit || limit <= 0.0)
                return std::pair<double, double>(fx, fy);

            const double scale = limit / mag;
            return std::pair<double, double>(fx * scale, fy * scale);
        };

        // ============================================================================
        // Part 3: 计算各方向力（前左、前右、后左、后右各轮独立）
        // ============================================================================
        // 侧向和纵向加速度（用于载荷转移计算）
        const double ay = r * vXBody;  // 横向加速度 = yaw_rate * v_x
        const double hCoG = this->params.height_COG;
        const double trackWidth = this->params.track_width;

        // 侧向载荷转移（轮对间）：内轮增加，外轮减少
        const double dFzSideLateral = (m * ay * hCoG) / trackWidth;

        // 纵向载荷转移（加速抬前轴压后轴，刹车抬后轴压前轴）
        const double dFzAxial = (m * ax * hCoG) / this->params.Wheelbase();

        // 考虑纵倾后的轴荷
        const double fzFrontAxle = fzFrontAxleTotal - dFzAxial;
        const double fzRearAxle = fzRearAxleTotal + dFzAxial;

        // 动态法向载荷（前轴）
        const double fzFL_dynamic = fzFrontAxle * 0.5 + dFzSideLateral;  // 左轮（内轮增加）
        const double fzFR_dynamic = fzFrontAxle * 0.5 - dFzSideLateral;  // 右轮（外轮减少）

        // 保证法向载荷非负（轮离地保护）
        const double fzFL_safe = std::max(fzFL_dynamic, 1e-3);
        const double fzFR_safe = std::max(fzFR_dynamic, 1e-3);

        // 动态法向载荷（后轴）
        const double fzRL_dynamic = fzRearAxle * 0.5 + dFzSideLateral;
        const double fzRR_dynamic = fzRearAxle * 0.5 - dFzSideLateral;
        
        const double fzRL_safe = std::max(fzRL_dynamic, 1e-3);
        const double fzRR_safe = std::max(fzRR_dynamic, 1e-3);

        // 前左轮
        const double slipFrontLeft = std::atan2(vYBody + lF * r, vXSafe) - steerFL;
        const double slipRatioFL = (wheelSpeedFL * wheelRadius - vXBody) / (vXSafe + eps);
        const double fyFL = -lateralSpeedScale * fzFL_safe * pacejkaMu(slipFrontLeft);
        const double fxFL = fzFL_safe * pacejkaMu(slipRatioFL);
        auto [fxFL_clamped, fyFL_clamped] = clampFrictionCircle(fxFL, fyFL, std::abs(D) * fzFL_safe);

        // 前右轮
        const double slipFrontRight = std::atan2(vYBody + lF * r, vXSafe) - steerFR;
        const double slipRatioFR = (wheelSpeedFR * wheelRadius - vXBody) / (vXSafe + eps);
        const double fyFR = -lateralSpeedScale * fzFR_safe * pacejkaMu(slipFrontRight);
        const double fxFR = fzFR_safe * pacejkaMu(slipRatioFR);
        auto [fxFR_clamped, fyFR_clamped] = clampFrictionCircle(fxFR, fyFR, std::abs(D) * fzFR_safe);

        // 后左轮
        const double slipRearLeft = std::atan2(vYBody - lR * r, vXSafe);
        const double slipRatioRL = (wheelSpeedRL * wheelRadius - vXBody) / (vXSafe + eps);
        const double fyRL = -lateralSpeedScale * fzRL_safe * pacejkaMu(slipRearLeft);
        const double fxRL = fzRL_safe * pacejkaMu(slipRatioRL);
        auto [fxRL_clamped, fyRL_clamped] = clampFrictionCircle(fxRL, fyRL, std::abs(D) * fzRL_safe);

        // 后右轮
        const double slipRearRight = std::atan2(vYBody - lR * r, vXSafe);
        const double slipRatioRR = (wheelSpeedRR * wheelRadius - vXBody) / (vXSafe + eps);
        const double fyRR = -lateralSpeedScale * fzRR_safe * pacejkaMu(slipRearRight);
        const double fxRR = fzRR_safe * pacejkaMu(slipRatioRR);
        auto [fxRR_clamped, fyRR_clamped] = clampFrictionCircle(fxRR, fyRR, std::abs(D) * fzRR_safe);

        // ============================================================================
        // Part 4: 赋值
        // ============================================================================

        this->tireForces.front_left.longitudinal_force = fxFL_clamped;
        this->tireForces.front_right.longitudinal_force = fxFR_clamped;
        this->tireForces.rear_left.longitudinal_force = fxRL_clamped;
        this->tireForces.rear_right.longitudinal_force = fxRR_clamped;

        this->tireForces.front_left.lateral_force = fyFL_clamped;
        this->tireForces.front_right.lateral_force = fyFR_clamped;
        this->tireForces.rear_left.lateral_force = fyRL_clamped;
        this->tireForces.rear_right.lateral_force = fyRR_clamped;

    }

private:
    double prevVXBody_ = 0.0;
    bool vXBodyInitialized_ = false;
};