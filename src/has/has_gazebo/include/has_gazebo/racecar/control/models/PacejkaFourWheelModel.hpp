#pragma once

#include <algorithm>
#include <cmath>
#include <utility>

#include "has_gazebo/racecar/control/VehicleModel.hpp"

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
            const double wheelbase = std::max(this->params_.Wheelbase(), kParamEps);
            const double trackWidth = std::max(this->params_.track_width, kParamEps);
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
        //    制动模式（kBrake）：目标轮速恒为 0，减速度上限取命令中的制动减速度，
        //    与加速/减速平级（均为纵向执行器的限幅跟踪，只是限幅来源不同）。
        const double targetWheelSpeed = std::clamp(
            cmd.linear_velocity / wheelRadius,
            -maxWheelSpeed,
            maxWheelSpeed);

        const double speedDelta = targetWheelSpeed - this->wheelSpeedCmd_;
        const double maxWheelAccelStep = this->params_.max_wheel_acceleration * dt;
        const double maxWheelDecelStep = this->params_.max_wheel_deceleration * dt;
        double maxWheelStep = maxWheelDecelStep;
        if(cmd.mode == CommandMode::kBrake)
        {
            // 制动：向 0 收敛，速率上限 = 制动减速度请求（紧急通道，不受 max_wheel_deceleration 限制）
            maxWheelStep = std::max(cmd.brake_deceleration, 0.0) / wheelRadius * dt;
        }
        else
        {
            maxWheelStep = speedDelta >= 0.0 ? maxWheelAccelStep : maxWheelDecelStep;
        }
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
    // 单轮滑移量
    struct WheelSlip
    {
        double alpha = 0.0; // 滑移角（rad）
        double kappa = 0.0; // 滑移率（无量纲）
    };

    // 把整车速度换算到轮心，再投影到该轮所在平面，得到这个轮的滑移量。
    // xOffset/yOffset 为轮心在车体系的位置（x 向前、y 向左为正）。
    WheelSlip ComputeWheelSlip(const BodyState &body,
                               double xOffset, double yOffset,
                               double steer, double wheelSpeed) const
    {
        const double wheelRadius = std::max(this->params_.wheel_radius, kParamEps);

        // 轮心速度（车体系）：-y*r 一项即左右轮的纵向速度差
        const double vxWheel = body.vx - yOffset * body.r;
        const double vyWheel = body.vy + xOffset * body.r;

        // 投影到轮平面（随该轮转角旋转）
        const double cs = std::cos(steer);
        const double ss = std::sin(steer);
        const double vLong = cs * vxWheel + ss * vyWheel;
        const double vLat = -ss * vxWheel + cs * vyWheel;

        // 低速保护：参考速度取幅值下限，避免低速时滑移量发散
        const double vLongSafe = std::max(kMinReferenceSpeed, std::abs(vLong));

        WheelSlip slip;

        // 滑移角：用该轮自己的速度在轮平面内取角，等价于 atan2(vy轮, vx轮) - steer，
        // 但把 -y*r 与转角投影都算进去了。
        slip.alpha = std::atan2(vLat, vLongSafe);

        // 滑移率：参考速度取质心纵向速度，而不是该轮自己的 vLong。
        // 四轮共用一个轮速命令、且模型没有传动系，若逐轮各取自己的参考速度，
        // 内外轮的地面速度差会全部变成滑移率差 —— 等价于装了一个刚性锁死的
        // 差速器（实测使稳态转弯半径变成运动学值的 1.85 倍），并且让本应从动的
        // 前轮也产生驱动力。这两者都是模型结构撑不住的伪效应。
        // 要让逐轮滑移率有意义，前提是先有轮转动自由度与差速器模型。
        const double vRefSafe = std::max(kMinReferenceSpeed, std::abs(body.vx));
        slip.kappa = (wheelSpeed * wheelRadius - body.vx) / (vRefSafe + kSlipRatioEps);

        return slip;
    }

    void StepTires(const BodyState &body)
    {
        // Part 1: 取 Pacejka 参数 (从 RacecarParams 读取常数)
        // D（峰值附着系数）不在这里直接取用：它逐轮经 EffectivePeakMu 折算
        const double B = this->params_.tire_pacejka_b;
        const double C = this->params_.tire_pacejka_c;
        const double E = this->params_.tire_pacejka_e;

        // Pacejka Magic Formula：给定滑移量与该轮当前的峰值附着系数，算出附着系数 mu。
        // 峰值 dEff 逐轮给入（见下面的载荷敏感性），关闭时它恒等于 D。
        const auto pacejkaMu = [B, C, E](double slip, double dEff) {
            return dEff * std::sin(C * std::atan(B * (1.0 - E) * slip + E * std::atan(B * slip)));
        };

        // Part 2: 取 Pacejka 变量 (从车辆动力学状态提取滑移角、滑移率等)
        // 车辆物理参数
        const double m = std::max(this->params_.mass, kParamEps);
        const double g = this->params_.gravity;
        const double lF = this->params_.cog_to_front_axle;
        const double lR = this->params_.cog_to_rear_axle;

        // 基础法向载荷（重力 + 下压力）
        const double fDown = this->params_.aero_downforce_coeff * body.vx * body.vx;
        const double fzTotal = m * g + fDown;
        const double frontRatio = std::clamp(this->params_.front_axle_load_ratio, 0.0, 1.0);
        const double fzFrontAxleTotal = frontRatio * fzTotal;
        const double fzRearAxleTotal = (1.0 - frontRatio) * fzTotal;

        // 载荷敏感性的标称单轮载荷：取静态整车重量的四分之一（不含下压力，
        // 使它是一个与车速无关的固定参考值）
        const double fzNominalPerWheel = 0.25 * m * g;

        // 低速侧向力压制因子：静止时轮胎滑移角模型不适用，
        // 转向不会产生侧向力，kLowSpeedThreshold 以上恢复正常。
        const double lateralSpeedScale = std::min(1.0, std::abs(body.vx) / kLowSpeedThreshold);

        // 质心加速度：取上一子步的车体系合力（a = F/m）。
        // 不用速度差分：一是 dvx/dt = ax + r*vy，差分值会混入 r*vy 这一项；
        // 二是除以子步长相当于把状态里的抖动放大 1/dt 倍。
        const double ax = this->prevFxBody_ / m;
        const double ay = this->prevFyBody_ / m;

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
        const double trackWidth = std::max(this->params_.track_width, kParamEps);
        const double wheelbase = std::max(this->params_.Wheelbase(), kParamEps);

        // 纵向载荷转移（加速抬前轴压后轴，刹车抬后轴压前轴）
        const double dFzAxial = (m * ax * hCoG) / wheelbase;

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

        // Part 4: 逐轮解算轮胎力（结果表达在各自的轮平面内，由合力段再转到车体系）
        const double halfTrack = 0.5 * trackWidth;

        struct WheelInput
        {
            double x; // 轮心纵向位置（车体系，m）
            double y; // 轮心侧向位置（车体系，左正，m）
            const WheelState *state; // 该轮的转角与轮速
            double fz; // 该轮法向载荷（N）
            TireForce *force; // 输出
        };

        const WheelInput wheels[4] = {
            {lF, +halfTrack, &this->wheelState_.front_left, fzFL_safe, &this->tireForces_.front_left},
            {lF, -halfTrack, &this->wheelState_.front_right, fzFR_safe, &this->tireForces_.front_right},
            {-lR, +halfTrack, &this->wheelState_.rear_left, fzRL_safe, &this->tireForces_.rear_left},
            {-lR, -halfTrack, &this->wheelState_.rear_right, fzRR_safe, &this->tireForces_.rear_right},
        };

        for(const auto &wheel : wheels)
        {
            const WheelSlip slip = ComputeWheelSlip(body, wheel.x, wheel.y,
                                                    wheel.state->steering_angle,
                                                    wheel.state->wheel_speed);

            // 载荷敏感性：该轮当前的峰值附着系数
            const double dEff = EffectivePeakMu(wheel.fz, fzNominalPerWheel);

            const double fy = -lateralSpeedScale * wheel.fz * pacejkaMu(slip.alpha, dEff);
            const double fx = wheel.fz * pacejkaMu(slip.kappa, dEff);
            const auto [fxClamped, fyClamped] = clampFrictionCircle(fx, fy, std::abs(dEff) * wheel.fz);

            wheel.force->longitudinal_force = fxClamped;
            wheel.force->lateral_force = fyClamped;
        }
    }

    // 轮胎载荷敏感性：峰值附着系数随法向载荷偏离标称值而下降。
    // 这是载荷转移能影响操纵特性的根本原因——若 mu 峰值与 Fz 无关，
    // 同轴两轮滑移角相同时 (Fz_L + Fz_R) * mu 恒定，载荷转移会被精确抵消。
    // tire_load_sensitivity = 0 时恒返回 D，行为与该参数引入前完全一致。
    double EffectivePeakMu(double fz, double fzNominal) const
    {
        const double D = this->params_.tire_pacejka_d;
        const double k = this->params_.tire_load_sensitivity;
        if(k <= 0.0)
            return D;

        return std::max(D * (1.0 - k * (fz / std::max(fzNominal, kParamEps) - 1.0)), 0.0);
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
