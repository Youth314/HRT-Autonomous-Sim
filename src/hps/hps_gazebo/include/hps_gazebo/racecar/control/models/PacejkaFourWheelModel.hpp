#pragma once

#include <algorithm>
#include <cmath>
#include <utility>

#include "hps_gazebo/racecar/control/VehicleModel.hpp"

// Pacejka 四轮整车模型（原 Executor -> Tire -> Force -> Integrator 链路的合并版）：
// - 执行器段：转向角/轮速限幅（可选 Ackermann 左右轮转向几何）；
// - 轮胎段：Pacejka Magic Formula + 载荷转移 + 摩擦圆限幅；
// - 合力段：四轮局部力转车体系合成整车力与偏航力矩（含气动阻力、低速偏航阻尼）；
// - 积分段：平面刚体显式欧拉。
// 全链路统一在车体系计算，仅积分段最后把速度换回世界系写入状态。
// 内部以不超过 kMaxSubStep 的子步推进整条链，保证显式积分稳定性。
class PacejkaFourWheelModel : public VehicleModel
{
public:
    virtual ~PacejkaFourWheelModel() = default;

    void SetParams(const RacecarParams &params) override
    {
        this->params_ = params;
    }

    void Reset(const RacecarDynamics &initialDynamics,
               const RacecarWheel &initialWheelState = {}) override
    {
        this->dynamics_ = initialDynamics;
        this->wheelState_ = initialWheelState;
        this->tireForces_ = {};

        // 执行器状态以初始轮状态播种（默认全零，即静止直行）
        this->steerCmd_ = (initialWheelState.front_left.steering_angle +
                           initialWheelState.front_right.steering_angle) / 2.0;
        this->wheelSpeedCmd_ = initialWheelState.rear_left.wheel_speed;

        this->prevFxBody_ = 0.0;
        this->prevFyBody_ = 0.0;
    }

    void Step(const ControlCommand &cmd, double dt) override
    {
        if(dt <= 0.0)
            return;

        // 将外部 dt 分解为不超过 kMaxSubStep 的内部子步，保证显式积分稳定性
        const int nSteps = std::max(1, static_cast<int>(std::ceil(dt / kMaxSubStep)));
        const double subDt = dt / static_cast<double>(nSteps);

        for(int i = 0; i < nSteps; i++)
        {
            StepActuators(cmd, subDt);
            // 车体系速度状态每子步只解算一次，后续各段共用
            const BodyState body = CurrentBodyState();
            StepTires(body);
            const BodyWrench wrench = ComputeWrench(body);
            // 缓存车体系合力，供下一子步的载荷转移取用（a = F/m）
            this->prevFxBody_ = wrench.force_x;
            this->prevFyBody_ = wrench.force_y;
            IntegrateState(subDt, body, wrench);
            ApplyStandstillClamp(cmd);
        }
    }

    const RacecarDynamics &GetDynamics() const override
    {
        return this->dynamics_;
    }

    void FillDebugSnapshot(RacecarDebugSnapshot &snapshot) const override
    {
        snapshot.wheel_state = this->wheelState_;
        snapshot.tire_forces = this->tireForces_;
    }

private:
    // ============================================================================
    // 模型内部常量：集中放置便于对照调整，改动前请先读各自注释
    // ============================================================================
    // 内部子步上限（s）。显式欧拉的稳定域直接依赖它：轮胎侧偏刚度产生的最快特征值
    // 约为 (Cf*lF^2 + Cr*lR^2) / (yaw_inertia * vx)，低速时与 1/vx 成正比，
    // 要求 特征值 * 子步长 < 2。放宽此值、或调大 Pacejka B/D、或调小 yaw_inertia，
    // 都会压缩这个余量，必须重新核算。
    static constexpr double kMaxSubStep = 0.001;
    // 滑移量参考速度下限（m/s）：低速时以此为分母，避免滑移角/滑移率发散
    static constexpr double kMinReferenceSpeed = 0.1;
    // 低速阈值（m/s）：以下线性压制侧向力、线性介入低速偏航阻尼
    static constexpr double kLowSpeedThreshold = 0.5;
    // 低速偏航阻尼系数（N·m·s/rad）：消除减速停车过程中残余的横摆角速度
    static constexpr double kLowSpeedYawDamping = 1000.0;
    // 单轮法向载荷下限（N）：轮离地保护，避免出现负载荷
    static constexpr double kMinNormalLoad = 1e-3;
    // 滑移率分母附加项，避免除零
    static constexpr double kSlipRatioEps = 1e-3;
    // Ackermann 单轮转向半径下限（m）：小于此值时退化为平均转角
    static constexpr double kMinAckermannRadius = 0.1;
    // 零速箝位阈值（m/s 与 rad/s）：命令为零且整车运动量低于此值时直接停住。
    // 纵向力在 vx 穿越 0 时会反向，本质是干摩擦，不箝位会留下约
    // 加速度*子步长 量级的往复颤振。
    static constexpr double kStandstillSpeed = 0.02;
    static constexpr double kStandstillYawRate = 0.02;
    // 参数兜底下限，用于避免除零
    static constexpr double kParamEps = 1e-6;

    // 车体系速度状态（每子步解算一次，各段共用）
    struct BodyState
    {
        double vx = 0.0; // 车体系纵向速度（m/s）
        double vy = 0.0; // 车体系侧向速度（m/s）
        double r = 0.0; // 偏航角速度（rad/s）
    };

    // 整车等效 wrench（车体系，平面模型只用到这三个分量）
    struct BodyWrench
    {
        double force_x = 0.0;
        double force_y = 0.0;
        double torque_z = 0.0;
    };

    // 由世界系状态解算车体系速度
    BodyState CurrentBodyState() const
    {
        const double c = std::cos(this->dynamics_.yaw);
        const double s = std::sin(this->dynamics_.yaw);

        BodyState body;
        body.vx = c * this->dynamics_.x_vel + s * this->dynamics_.y_vel;
        body.vy = -s * this->dynamics_.x_vel + c * this->dynamics_.y_vel;
        body.r = this->dynamics_.yaw_rate;
        return body;
    }

    // ============================================================================
    // 执行器段：命令 -> 轮状态（转向角/轮速限幅）
    // ============================================================================
    void StepActuators(const ControlCommand &cmd, double dt)
    {
        // 提取参数
        const double maxSteeringAngle = this->params_.max_steering_angle;
        const double maxSteeringRate = this->params_.max_steering_angle_rate;
        const double wheelRadius = std::max(this->params_.wheel_radius, kParamEps);
        const double maxWheelSpeed = this->params_.max_wheel_speed;

        // 1) 方向执行器：目标转角限幅 + 角速度限幅
        // 执行器自身持有转角状态，不从左右前轮角反推：启用 Ackermann 几何后
        // 左右轮角的平均值并不等于下发的平均转角（atan 非线性，满舵时偏差约 3%），
        // 反推会把这个偏差喂回限幅器，形成稳态误差。
        const double targetSteer = std::clamp(
            cmd.steering_angle,
            -maxSteeringAngle,
            maxSteeringAngle);

        const double steerDelta = targetSteer - this->steerCmd_;
        const double maxSteerStep = maxSteeringRate * dt;
        this->steerCmd_ += std::clamp(steerDelta, -maxSteerStep, maxSteerStep);

        // 写入下一个转角（后轮不转；前轮按是否启用 Ackermann 几何区分左右）
        if(this->params_.ackermann_steering)
        {
            const double wheelbase = this->params_.Wheelbase();
            const double trackWidth = this->params_.track_width;
            this->wheelState_.front_left.steering_angle = CalculateAckermannAngle(this->steerCmd_, wheelbase, trackWidth, true);
            this->wheelState_.front_right.steering_angle = CalculateAckermannAngle(this->steerCmd_, wheelbase, trackWidth, false);
        }
        else
        {
            this->wheelState_.front_left.steering_angle = this->steerCmd_;
            this->wheelState_.front_right.steering_angle = this->steerCmd_;
        }
        this->wheelState_.rear_left.steering_angle = 0.0;
        this->wheelState_.rear_right.steering_angle = 0.0;

        // 2) 纵向执行器：线速度指令转轮速 + 加减速度限幅（分正反向）
        const double targetWheelSpeed = std::clamp(
            cmd.linear_velocity / wheelRadius,
            -maxWheelSpeed,
            maxWheelSpeed);

        const double speedDelta = targetWheelSpeed - this->wheelSpeedCmd_;
        const double maxWheelAccelStep = this->params_.max_wheel_acceleration * dt;
        const double maxWheelDecelStep = this->params_.max_wheel_deceleration * dt;
        const double maxWheelStep = speedDelta >= 0.0 ? maxWheelAccelStep : maxWheelDecelStep;
        this->wheelSpeedCmd_ += std::clamp(speedDelta, -maxWheelStep, maxWheelStep);

        // 写入下一个轮速（四轮同速）
        this->wheelState_.front_left.wheel_speed = this->wheelSpeedCmd_;
        this->wheelState_.front_right.wheel_speed = this->wheelSpeedCmd_;
        this->wheelState_.rear_left.wheel_speed = this->wheelSpeedCmd_;
        this->wheelState_.rear_right.wheel_speed = this->wheelSpeedCmd_;
    }

    // 零速箝位：命令为零且整车运动量已经很小时，直接把速度与角速度归零。
    // 纵向力来自 Pacejka 的滑移率支路，在 vx 穿越 0 时符号翻转（干摩擦特性），
    // 不箝位时会在 0 附近往复颤振，位姿差分出的 /sim/odom 速度也会跟着抖。
    void ApplyStandstillClamp(const ControlCommand &cmd)
    {
        if(std::abs(cmd.linear_velocity) > kStandstillSpeed)
            return;
        // 速度幅值与坐标系无关，直接用世界系分量判断即可
        if(std::hypot(this->dynamics_.x_vel, this->dynamics_.y_vel) > kStandstillSpeed)
            return;
        if(std::abs(this->dynamics_.yaw_rate) > kStandstillYawRate)
            return;

        this->dynamics_.x_vel = 0.0;
        this->dynamics_.y_vel = 0.0;
        this->dynamics_.yaw_rate = 0.0;
    }

    // 根据平均转向角和 Ackermann 几何计算单个轮的转角
    // 标准 Ackermann 公式：左轮 δL = atan(L / (R - tw/2)), 右轮 δR = atan(L / (R + tw/2))
    // isLeft: true 为左轮，false 为右轮
    double CalculateAckermannAngle(double avgSteer, double wheelbase, double trackWidth, bool isLeft) const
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
        // 左转时 radius > 0，左轮为内轮（半径更小）；右转时 radius < 0，
        // 两轮半径同为负值，|radius - trackOffset| 更大，此时右轮才是内轮。
        double trackOffset = trackWidth / 2.0;
        double radiusAtWheel;
        if(isLeft)
            radiusAtWheel = radius - trackOffset;  // 左轮转向半径
        else
            radiusAtWheel = radius + trackOffset;  // 右轮转向半径

        // 防止数值异常：当转向半径过小或接近0时的保护
        if(std::abs(radiusAtWheel) < kMinAckermannRadius)  // radiusAtWheel 太小时
            return avgSteer;  // 直接返回平均转角作为近似

        // 计算实际转角：δ = atan(L / R)，转角符号由转向半径的符号带出。
        // 注意不能写成 atan2(wheelbase, radiusAtWheel)：wheelbase 恒为正，
        // atan2 的返回值恒落在 (0, π)，右转（radiusAtWheel < 0）时会得到
        // π - |δ| 这样接近 180° 的转角。
        double steerAngle = std::atan(wheelbase / radiusAtWheel);

        return steerAngle;
    }

    // ============================================================================
    // 轮胎段：轮状态 + 整车状态 -> 四轮轮胎力（Pacejka + 载荷转移 + 摩擦圆）
    // ============================================================================
    void StepTires(const BodyState &body)
    {
        // Part 1: 取 Pacejka 参数 (从 RacecarParams 读取常数)
        const double B = this->params_.tire_pacejka_b;
        const double C = this->params_.tire_pacejka_c;
        const double D = this->params_.tire_pacejka_d;
        const double E = this->params_.tire_pacejka_e;

        // Pacejka Magic Formula：计算滑移角/滑移率对应的附着系数 mu
        const auto pacejkaMu = [B, C, D, E](double slip) {
            return D * std::sin(C * std::atan(B * (1.0 - E) * slip + E * std::atan(B * slip)));
        };

        // Part 2: 取 Pacejka 变量 (从车辆动力学状态提取滑移角、滑移率等)
        // 车辆物理参数
        const double m = std::max(this->params_.mass, kParamEps);
        const double g = this->params_.gravity;
        const double lF = this->params_.cog_to_front_axle;
        const double lR = this->params_.cog_to_rear_axle;
        const double wheelRadius = std::max(this->params_.wheel_radius, kParamEps);

        // 基础法向载荷（重力 + 下压力）
        const double fDown = this->params_.aero_downforce_coeff * body.vx * body.vx;
        const double fzTotal = m * g + fDown;
        const double frontRatio = std::clamp(this->params_.front_axle_load_ratio, 0.0, 1.0);
        const double fzFrontAxleTotal = frontRatio * fzTotal;
        const double fzRearAxleTotal = (1.0 - frontRatio) * fzTotal;

        // 低速保护（kMinReferenceSpeed 以下才箝位，避免低速时持续的伪侧向力）
        const double vXSafe = std::max(kMinReferenceSpeed, std::abs(body.vx));

        // 低速侧向力压制因子：静止时轮胎滑移角模型不适用，
        // 转向不会产生侧向力，kLowSpeedThreshold 以上恢复正常。
        const double lateralSpeedScale = std::min(1.0, std::abs(body.vx) / kLowSpeedThreshold);

        // 质心加速度：取上一子步的车体系合力（a = F/m）。
        // 不用速度差分：一是 dvx/dt = ax + r*vy，差分值会混入 r*vy 这一项；
        // 二是除以子步长相当于把状态里的抖动放大 1/dt 倍。
        const double ax = this->prevFxBody_ / m;
        const double ay = this->prevFyBody_ / m;

        // 各轮的转向角和轮速
        const double steerFL = this->wheelState_.front_left.steering_angle;
        const double steerFR = this->wheelState_.front_right.steering_angle;
        const double wheelSpeedFL = this->wheelState_.front_left.wheel_speed;
        const double wheelSpeedFR = this->wheelState_.front_right.wheel_speed;
        const double wheelSpeedRL = this->wheelState_.rear_left.wheel_speed;
        const double wheelSpeedRR = this->wheelState_.rear_right.wheel_speed;

        // 摩擦圆限幅函数
        const auto clampFrictionCircle = [](double fx, double fy, double limit) {
            const double mag = std::hypot(fx, fy);
            if(mag <= limit || limit <= 0.0)
                return std::pair<double, double>(fx, fy);

            const double scale = limit / mag;
            return std::pair<double, double>(fx * scale, fy * scale);
        };

        // Part 3: 计算各方向力（前左、前右、后左、后右各轮独立）
        const double hCoG = this->params_.height_COG;
        const double trackWidth = this->params_.track_width;

        // 纵向载荷转移（加速抬前轴压后轴，刹车抬后轴压前轴）
        const double dFzAxial = (m * ax * hCoG) / this->params_.Wheelbase();

        // 考虑纵倾后的轴荷
        const double fzFrontAxle = fzFrontAxleTotal - dFzAxial;
        const double fzRearAxle = fzRearAxleTotal + dFzAxial;

        // 侧向载荷转移：外侧车轮加载、内侧卸载。
        // 车体系 +y 朝左，左转时 ay > 0，外侧为右轮。
        // 绕滚转轴取矩得到的是「前后轴转移量之和」等于 m*ay*h/track，
        // 需按轴分配（此处按静态轴荷比例；讲究的做法是按前后侧倾刚度分配），
        // 不能两轴各用全量——那样整车总转移量会是正确值的两倍。
        const double dFzLateralTotal = (m * ay * hCoG) / trackWidth;
        const double dFzLateralFront = frontRatio * dFzLateralTotal;
        const double dFzLateralRear = (1.0 - frontRatio) * dFzLateralTotal;

        // 动态法向载荷（前轴）
        const double fzFL_dynamic = fzFrontAxle * 0.5 - dFzLateralFront;  // 左轮（左转时为内轮，卸载）
        const double fzFR_dynamic = fzFrontAxle * 0.5 + dFzLateralFront;  // 右轮（左转时为外轮，加载）

        // 保证法向载荷非负（轮离地保护）
        const double fzFL_safe = std::max(fzFL_dynamic, kMinNormalLoad);
        const double fzFR_safe = std::max(fzFR_dynamic, kMinNormalLoad);

        // 动态法向载荷（后轴）
        const double fzRL_dynamic = fzRearAxle * 0.5 - dFzLateralRear;
        const double fzRR_dynamic = fzRearAxle * 0.5 + dFzLateralRear;

        const double fzRL_safe = std::max(fzRL_dynamic, kMinNormalLoad);
        const double fzRR_safe = std::max(fzRR_dynamic, kMinNormalLoad);

        // 前左轮
        const double slipFrontLeft = std::atan2(body.vy + lF * body.r, vXSafe) - steerFL;
        const double slipRatioFL = (wheelSpeedFL * wheelRadius - body.vx) / (vXSafe + kSlipRatioEps);
        const double fyFL = -lateralSpeedScale * fzFL_safe * pacejkaMu(slipFrontLeft);
        const double fxFL = fzFL_safe * pacejkaMu(slipRatioFL);
        auto [fxFL_clamped, fyFL_clamped] = clampFrictionCircle(fxFL, fyFL, std::abs(D) * fzFL_safe);

        // 前右轮
        const double slipFrontRight = std::atan2(body.vy + lF * body.r, vXSafe) - steerFR;
        const double slipRatioFR = (wheelSpeedFR * wheelRadius - body.vx) / (vXSafe + kSlipRatioEps);
        const double fyFR = -lateralSpeedScale * fzFR_safe * pacejkaMu(slipFrontRight);
        const double fxFR = fzFR_safe * pacejkaMu(slipRatioFR);
        auto [fxFR_clamped, fyFR_clamped] = clampFrictionCircle(fxFR, fyFR, std::abs(D) * fzFR_safe);

        // 后左轮
        const double slipRearLeft = std::atan2(body.vy - lR * body.r, vXSafe);
        const double slipRatioRL = (wheelSpeedRL * wheelRadius - body.vx) / (vXSafe + kSlipRatioEps);
        const double fyRL = -lateralSpeedScale * fzRL_safe * pacejkaMu(slipRearLeft);
        const double fxRL = fzRL_safe * pacejkaMu(slipRatioRL);
        auto [fxRL_clamped, fyRL_clamped] = clampFrictionCircle(fxRL, fyRL, std::abs(D) * fzRL_safe);

        // 后右轮
        const double slipRearRight = std::atan2(body.vy - lR * body.r, vXSafe);
        const double slipRatioRR = (wheelSpeedRR * wheelRadius - body.vx) / (vXSafe + kSlipRatioEps);
        const double fyRR = -lateralSpeedScale * fzRR_safe * pacejkaMu(slipRearRight);
        const double fxRR = fzRR_safe * pacejkaMu(slipRatioRR);
        auto [fxRR_clamped, fyRR_clamped] = clampFrictionCircle(fxRR, fyRR, std::abs(D) * fzRR_safe);

        // Part 4: 赋值
        this->tireForces_.front_left.longitudinal_force = fxFL_clamped;
        this->tireForces_.front_right.longitudinal_force = fxFR_clamped;
        this->tireForces_.rear_left.longitudinal_force = fxRL_clamped;
        this->tireForces_.rear_right.longitudinal_force = fxRR_clamped;

        this->tireForces_.front_left.lateral_force = fyFL_clamped;
        this->tireForces_.front_right.lateral_force = fyFR_clamped;
        this->tireForces_.rear_left.lateral_force = fyRL_clamped;
        this->tireForces_.rear_right.lateral_force = fyRR_clamped;
    }

    // ============================================================================
    // 合力段：四轮局部轮胎力 -> 整车等效 wrench（车体系）
    // ============================================================================
    BodyWrench ComputeWrench(const BodyState &body) const
    {
        const double lF = this->params_.cog_to_front_axle;
        const double lR = this->params_.cog_to_rear_axle;
        const double halfTrack = 0.5 * this->params_.track_width;
        const double cDrag = this->params_.aero_drag_coeff;

        struct WheelInput
        {
            double x;
            double y;
            double steer;
            TireForce force;
        };

        const WheelInput wheels[4] = {
            {lF, +halfTrack, this->wheelState_.front_left.steering_angle, this->tireForces_.front_left},
            {lF, -halfTrack, this->wheelState_.front_right.steering_angle, this->tireForces_.front_right},
            {-lR, +halfTrack, this->wheelState_.rear_left.steering_angle, this->tireForces_.rear_left},
            {-lR, -halfTrack, this->wheelState_.rear_right.steering_angle, this->tireForces_.rear_right},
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

        // 在车体系纵向加入气动阻力。
        const double fDrag = cDrag * body.vx * std::abs(body.vx);
        fxBodyTotal -= fDrag;

        // 低速偏航阻尼：静止时轮胎被横向拖拽产生阻力矩，
        // 消除减速过程中积累的残余横摆角速度。
        // kLowSpeedThreshold 以下按车速线性介入，高速时 Pacejka 自身提供偏航阻尼。
        const double lowSpeedFactor = std::max(0.0, 1.0 - std::abs(body.vx) / kLowSpeedThreshold);
        mzTotal -= kLowSpeedYawDamping * lowSpeedFactor * body.r;

        BodyWrench wrench;
        wrench.force_x = fxBodyTotal;
        wrench.force_y = fyBodyTotal;
        wrench.torque_z = mzTotal;
        return wrench;
    }

    // ============================================================================
    // 积分段：整车 wrench -> 整车状态（平面刚体显式欧拉）
    // ============================================================================
    void IntegrateState(double dt, const BodyState &body, const BodyWrench &wrench)
    {
        const double m = std::max(this->params_.mass, kParamEps);
        const double iz = std::max(this->params_.yaw_inertia, kParamEps);

        const double vXDot = body.r * body.vy + wrench.force_x / m;
        const double vYDot = -body.r * body.vx + wrench.force_y / m;
        const double rDot = wrench.torque_z / iz;

        const double vXNext = body.vx + vXDot * dt;
        const double vYNext = body.vy + vYDot * dt;
        const double rNext = body.r + rDot * dt;

        // 先更新偏航角（用新角速度），再以新偏航角一致地做坐标变换
        this->dynamics_.yaw += rNext * dt;
        const double newYaw = this->dynamics_.yaw;
        const double cNew = std::cos(newYaw);
        const double sNew = std::sin(newYaw);

        // 车体系速度换回世界系后写入状态，位移用同一组速度推进
        this->dynamics_.x_vel = cNew * vXNext - sNew * vYNext;
        this->dynamics_.y_vel = sNew * vXNext + cNew * vYNext;
        this->dynamics_.x += this->dynamics_.x_vel * dt;
        this->dynamics_.y += this->dynamics_.y_vel * dt;
        this->dynamics_.yaw_rate = rNext;
    }

    RacecarParams params_; // 车辆参数

    RacecarDynamics dynamics_; // 当前整车状态
    RacecarWheel wheelState_; // 当前轮状态
    RacecarTire tireForces_; // 当前轮胎力

    double steerCmd_ = 0.0; // 执行器当前转角（限幅后的平均转角，Ackermann 前）
    double wheelSpeedCmd_ = 0.0; // 执行器当前轮速（rad/s）

    double prevFxBody_ = 0.0; // 上一子步的车体系纵向合力（N），用于求纵向加速度
    double prevFyBody_ = 0.0; // 上一子步的车体系侧向合力（N），用于求侧向加速度
};
