#pragma once

#include <algorithm>
#include <cmath>
#include <string>

#include <yaml-cpp/yaml.h>

#include <gz/common/Console.hh>

#include "has_gazebo/racecar/control/VehicleModel.hpp"

// DynamicBicycleModel：EUFS DynamicBicycle 单轨自行车模型的原汁原味移植。
// 原版位于 simulation_ros2-humble 的
//   eufs_sim/eufs_models/src/dynamic_bicycle.cpp + vehicle_model.cpp + Param 结构
// 这里的动力学公式、参数 decode 语义（tire_coefficient 折算、l_F/l_R 派生）、
// 低速运动学混合修正（_fKinCorrection）与输入/状态限幅全部逐字保留。
//
// 参数完全来自本模型自己的配置文件（vehicle_model_config 指向
// has_description/config/vehicle_models/dynamic_bicycle.yaml），不使用
// RacecarParams（SetParams 为空实现）。
//
// 两处受 HAS 接口所迫的适配（对应 EUFS 插件层逻辑，非模型本身）：
// 1. 转向速率限幅：EUFS 在 gazebo_ros_race_car_model.cpp 用
//    _max_steering_rate = (delta.max - delta.min) / steering_lock_time 限幅，
//    这里搬进 Step 开头，执行器持有 steerCmd_ 状态；
// 2. 纵向命令：EUFS 默认 acceleration 模式吃 acc+delta，HAS 只给线速度，
//    按 EUFS 的 velocity 模式在 Step 内换算 acc = (v_cmd - |v|) / dt。
//
// 坐标系：内部状态镜像 EUFS State（v_x/v_y 为车体系速度、x/y/yaw 为世界系
// 位置），Step 末尾把车体系速度旋转回世界系写入 dynamics_。
class DynamicBicycleModel : public VehicleModel
{
public:
    struct Inertia
    {
        double m = 0.0;
        double g = 0.0;
        double I_z = 0.0;
    };

    struct Kinematics
    {
        double l = 0.0;          // 轴距
        double b_F = 0.0;        // 质心到前轴（仅注释用，decode 不参与）
        double b_R = 0.0;        // 质心到后轴（仅注释用，decode 不参与）
        double w_front = 0.0;    // 前轴载荷占比
        double axle_width = 0.0; // 轮距（仅滑移角计算用）
        double l_F = 0.0;        // 派生：l * (1 - w_front)
        double l_R = 0.0;        // 派生：l * w_front
    };

    struct Tire
    {
        double tire_coefficient = 1.0;
        double B = 0.0;
        double C = 0.0;
        double D = 0.0;
        double E = 0.0;
        double radius = 0.0;
    };

    struct Aero
    {
        double c_down = 0.0;
        double c_drag = 0.0;
    };

    struct InputRanges
    {
        double acc_min = 0.0;
        double acc_max = 0.0;
        double vel_min = 0.0;
        double vel_max = 0.0;
        double delta_min = 0.0;
        double delta_max = 0.0;
    };

    // 镜像 EUFS Param 结构的参数集
    struct Params
    {
        Inertia inertia;
        Kinematics kinematics;
        Tire tire;
        Aero aero;
        InputRanges input_ranges;
        double steering_lock_time = 1.0; // EUFS world SDF 的 <steeringLockTime>
    };

    explicit DynamicBicycleModel(const std::string &configPath);

    void SetParams(const RacecarParams &params) override
    {
        (void)params; // 本模型参数来自配置文件，不使用 RacecarParams
    }

    void Reset(const RacecarDynamics &initialDynamics,
               const RacecarWheel &initialWheelState = {}) override;

    void Step(const ControlCommand &cmd, double dt) override;

    const RacecarDynamics &GetDynamics() const override
    {
        return this->dynamics_;
    }

    void FillDebugSnapshot(RacecarDebugSnapshot &snapshot) const override;

private:
    // 镜像 EUFS eufs::models::State 的积分状态（v_x/v_y 车体系，x/y/yaw 世界系）
    struct BodyState
    {
        double x = 0.0;
        double y = 0.0;
        double yaw = 0.0;
        double v_x = 0.0;
        double v_y = 0.0;
        double r_z = 0.0;
        double a_x = 0.0;
        double a_y = 0.0;
    };

    static bool LoadParamsFromYaml(const std::string &path, Params &out);
    static double Clamp(double v, double lo, double hi);

    // ---- 以下方法逐字保留 EUFS DynamicBicycle / VehicleModel 的公式 ----
    // updateState 主体：输入限幅 -> 力 -> 积分 -> 运动学修正 -> 状态校验
    void UpdateState(BodyState &state, double acc, double vel, double delta, double dt);
    // 原 getSlipAngle（axle_width 参与分母）
    double GetSlipAngle(const BodyState &x, double delta, bool is_front) const;
    // 原 _getFy（每轴 Pacejka）
    double GetFy(const double Fz, bool front, double slip_angle) const;
    // 原 _getFx（反向不允许负 acc）
    double GetFx(const BodyState &x, double acc) const;
    double GetNormalForce(const BodyState &x) const;
    double GetFdown(const BodyState &x) const;
    double GetFdrag(const BodyState &x) const;
    double GetDownForceFront(const double Fz) const;
    double GetDownForceRear(const double Fz) const;
    // 原 _f（车身动力学）
    BodyState F(const BodyState &x, double delta, double Fx, double FyF, double FyR) const;
    // 原 _fKinCorrection（低速运动学混合修正）
    BodyState FKinCorrection(const BodyState &x_in, const BodyState &x_state, double delta,
                             double Fx, double dt) const;

    Params params_;
    bool paramsLoaded_ = false;

    BodyState state_;          // 内部积分状态（车体系速度）
    RacecarDynamics dynamics_; // 对外世界系状态
    RacecarWheel wheelState_;

    double steerCmd_ = 0.0; // 执行器当前转向角（速率限幅后）

    // 最近一步的合力（调试快照用）：fxBody_ 为整车纵向合力，fyFront_/fyRear_ 为轴侧向力
    double fxBody_ = 0.0;
    double fyFront_ = 0.0;
    double fyRear_ = 0.0;
};

inline DynamicBicycleModel::DynamicBicycleModel(const std::string &configPath)
{
    if(!configPath.empty())
        this->paramsLoaded_ = LoadParamsFromYaml(configPath, this->params_);
    if(!this->paramsLoaded_)
    {
        ignerr << "DynamicBicycleModel: params not loaded from '" << configPath
               << "', vehicle will NOT move." << std::endl;
    }
}

inline bool DynamicBicycleModel::LoadParamsFromYaml(const std::string &path, Params &out)
{
    YAML::Node cfg;
    try
    {
        cfg = YAML::LoadFile(path);
    }
    catch(const std::exception &e)
    {
        ignwarn << "DynamicBicycleModel: failed to load '" << path << "': " << e.what()
                << std::endl;
        return false;
    }

    const YAML::Node &inertia = cfg["inertia"];
    const YAML::Node &kin = cfg["kinematics"];
    const YAML::Node &tire = cfg["tire"];
    const YAML::Node &aero = cfg["aero"];
    const YAML::Node &ranges = cfg["input_ranges"];
    if(!inertia || !kin || !tire || !aero || !ranges)
    {
        ignwarn << "DynamicBicycleModel: '" << path << "' missing required section(s): "
                << (inertia ? "" : "inertia ") << (kin ? "" : "kinematics ")
                << (tire ? "" : "tire ") << (aero ? "" : "aero ") << (ranges ? "" : "input_ranges")
                << std::endl;
        return false;
    }

        out.inertia.m = inertia["m"].as<double>();
        out.inertia.g = inertia["g"].as<double>();
        out.inertia.I_z = inertia["I_z"].as<double>();

        out.kinematics.l = kin["l"].as<double>();
        out.kinematics.b_F = kin["b_F"].as<double>();
        out.kinematics.b_R = kin["b_R"].as<double>();
        out.kinematics.w_front = kin["w_front"].as<double>();
        out.kinematics.axle_width = kin["axle_width"].as<double>();
        // 与 EUFS vehicle_param.hpp 的 decode 一致：l_F/l_R 由 l 与 w_front 派生
        out.kinematics.l_F = out.kinematics.l * (1.0 - out.kinematics.w_front);
        out.kinematics.l_R = out.kinematics.l * out.kinematics.w_front;

        out.tire.tire_coefficient = tire["tire_coefficient"].as<double>();
        out.tire.B = tire["B"].as<double>() / out.tire.tire_coefficient;
        out.tire.C = tire["C"].as<double>();
        out.tire.D = tire["D"].as<double>() * out.tire.tire_coefficient;
        out.tire.E = tire["E"].as<double>();
        out.tire.radius = tire["radius"].as<double>();

        out.aero.c_down = aero["C_Down"].as<double>();
        out.aero.c_drag = aero["C_drag"].as<double>();

        out.input_ranges.acc_min = ranges["acceleration"]["min"].as<double>();
        out.input_ranges.acc_max = ranges["acceleration"]["max"].as<double>();
        out.input_ranges.vel_min = ranges["velocity"]["min"].as<double>();
        out.input_ranges.vel_max = ranges["velocity"]["max"].as<double>();
        out.input_ranges.delta_min = ranges["steering"]["min"].as<double>();
        out.input_ranges.delta_max = ranges["steering"]["max"].as<double>();

        if(cfg["steering_lock_time"])
            out.steering_lock_time = cfg["steering_lock_time"].as<double>();

        return true;
}

inline double DynamicBicycleModel::Clamp(double v, double lo, double hi)
{
    return std::fmax(lo, std::fmin(hi, v));
}

inline void DynamicBicycleModel::Reset(const RacecarDynamics &initialDynamics,
                                       const RacecarWheel &initialWheelState)
{
    this->dynamics_ = initialDynamics;
    this->wheelState_ = initialWheelState;

    // 世界系初始速度旋转回车体系播种
    const double c = std::cos(initialDynamics.yaw);
    const double s = std::sin(initialDynamics.yaw);
    this->state_.x = initialDynamics.x;
    this->state_.y = initialDynamics.y;
    this->state_.yaw = initialDynamics.yaw;
    this->state_.v_x = c * initialDynamics.x_vel + s * initialDynamics.y_vel;
    this->state_.v_y = -s * initialDynamics.x_vel + c * initialDynamics.y_vel;
    this->state_.r_z = initialDynamics.yaw_rate;
    this->state_.a_x = 0.0;
    this->state_.a_y = 0.0;

    // 执行器状态以初始轮状态播种（默认全零，即静止直行）
    this->steerCmd_ = (initialWheelState.front_left.steering_angle +
                       initialWheelState.front_right.steering_angle) / 2.0;
    this->fxBody_ = 0.0;
    this->fyFront_ = 0.0;
    this->fyRear_ = 0.0;
}

inline void DynamicBicycleModel::Step(const ControlCommand &cmd, double dt)
{
    if(dt <= 0.0 || !this->paramsLoaded_)
        return;

    // 1) 转向执行器：目标转角按 EUFS 插件的 _max_steering_rate 限幅（零阶保持）
    //    _max_steering_rate = (delta.max - delta.min) / steering_lock_time
    const double maxSteeringRate =
        (this->params_.input_ranges.delta_max - this->params_.input_ranges.delta_min) /
        std::max(this->params_.steering_lock_time, 1e-6);
    const double steerDelta = cmd.steering_angle - this->steerCmd_;
    const double maxSteerStep = maxSteeringRate * dt;
    this->steerCmd_ += Clamp(steerDelta, -maxSteerStep, maxSteerStep);

    // 2) 纵向命令：HAS 只给线速度，按 EUFS 插件的 velocity 模式换算加速度
    //    acc = (v_cmd - |v|) / dt，随后在 UpdateState 内由 validateInput 限幅；
    //    制动模式（kBrake）：目标速度 0，加速度请求 = -制动减速度
    //    （EUFS 输入限幅仍生效，作为模型能力上限保护）。
    const double currentSpeed = std::hypot(this->state_.v_x, this->state_.v_y);
    double acc = (cmd.linear_velocity - currentSpeed) / dt;
    if(cmd.mode == CommandMode::kBrake)
    {
        acc = -cmd.brake_deceleration;
    }

    // 3) 原版 updateState（内部会做输入/状态限幅）
    UpdateState(this->state_, acc, cmd.linear_velocity, this->steerCmd_, dt);

    // 4) 写回世界系状态（z 平面模型不积分，保持不变）
    this->dynamics_.x = this->state_.x;
    this->dynamics_.y = this->state_.y;
    this->dynamics_.yaw = this->state_.yaw;
    const double c = std::cos(this->state_.yaw);
    const double s = std::sin(this->state_.yaw);
    this->dynamics_.x_vel = c * this->state_.v_x - s * this->state_.v_y;
    this->dynamics_.y_vel = s * this->state_.v_x + c * this->state_.v_y;
    this->dynamics_.yaw_rate = this->state_.r_z;
}

inline void DynamicBicycleModel::UpdateState(BodyState &state, double acc, double vel, double delta,
                                             double dt)
{
    // EUFS VehicleModel::validateInput：acc/vel/delta 限幅
    acc = Clamp(acc, this->params_.input_ranges.acc_min, this->params_.input_ranges.acc_max);
    vel = Clamp(vel, this->params_.input_ranges.vel_min, this->params_.input_ranges.vel_max);
    delta = Clamp(delta, this->params_.input_ranges.delta_min, this->params_.input_ranges.delta_max);

    const double Fz = GetNormalForce(state);

    const double slip_angle_front = GetSlipAngle(state, delta, true);
    const double FyF = GetFy(Fz, true, slip_angle_front);

    const double slip_angle_back = GetSlipAngle(state, delta, false);
    const double FyR = GetFy(Fz, false, slip_angle_back);

    // Drivetrain Model
    const double Fx = GetFx(state, acc);

    // Dynamics
    const BodyState x_dot_dyn = F(state, delta, Fx, FyF, FyR);

    // 显式欧拉（EUFS：state + x_dot * dt；a 不参与积分，这里只积分用到的字段）
    BodyState x_next_dyn = state;
    x_next_dyn.x += x_dot_dyn.x * dt;
    x_next_dyn.y += x_dot_dyn.y * dt;
    x_next_dyn.yaw += x_dot_dyn.yaw * dt;
    x_next_dyn.v_x += x_dot_dyn.v_x * dt;
    x_next_dyn.v_y += x_dot_dyn.v_y * dt;
    x_next_dyn.r_z += x_dot_dyn.r_z * dt;

    state = FKinCorrection(x_next_dyn, state, delta, Fx, dt);

    // Set the acceleration based on the change in velocity
    state.a_x = x_dot_dyn.v_x;
    state.a_y = x_dot_dyn.v_y;

    // EUFS VehicleModel::validateState：v_x 不小于 0（不支持倒车）
    state.v_x = std::max(0.0, state.v_x);

    // 缓存最近一步合力（调试快照用）
    this->fxBody_ = Fx;
    this->fyFront_ = FyF;
    this->fyRear_ = FyR;
}

inline double DynamicBicycleModel::GetSlipAngle(const BodyState &x, double delta,
                                                bool is_front) const
{
    // 原版：lever_arm_length = l * w_front（注意是 l*w_front，不是 l_F）
    const double lever_arm_length = this->params_.kinematics.l * this->params_.kinematics.w_front;
    const double v_x = std::max(1.0, x.v_x);

    if(!is_front)
        return std::atan((x.v_y - lever_arm_length * x.r_z) /
                         (v_x - 0.5 * this->params_.kinematics.axle_width * x.r_z));

    return std::atan((x.v_y + lever_arm_length * x.r_z) /
                     (v_x - 0.5 * this->params_.kinematics.axle_width * x.r_z)) -
           delta;
}

inline double DynamicBicycleModel::GetFy(const double Fz, bool front, double slip_angle) const
{
    const double Fz_axle = front ? GetDownForceFront(Fz) : GetDownForceRear(Fz);

    const double B = this->params_.tire.B;
    const double C = this->params_.tire.C;
    const double D = this->params_.tire.D;
    const double E = this->params_.tire.E;
    const double mu_y =
        D * std::sin(C * std::atan(B * (1.0 - E) * slip_angle + E * std::atan(B * slip_angle)));
    return Fz_axle * mu_y;
}

inline double DynamicBicycleModel::GetFx(const BodyState &x, double acc) const
{
    // EUFS：vx<=0 时不允许负 acc（防止静止状态被反向加速度拉着走）
    const double effective_acc = (x.v_x <= 0.0 && acc < 0.0) ? 0.0 : acc;
    return effective_acc * this->params_.inertia.m - GetFdrag(x);
}

inline double DynamicBicycleModel::GetNormalForce(const BodyState &x) const
{
    return this->params_.inertia.g * this->params_.inertia.m + GetFdown(x);
}

inline double DynamicBicycleModel::GetFdown(const BodyState &x) const
{
    return this->params_.aero.c_down * x.v_x * x.v_x;
}

inline double DynamicBicycleModel::GetFdrag(const BodyState &x) const
{
    return this->params_.aero.c_drag * x.v_x * x.v_x;
}

inline double DynamicBicycleModel::GetDownForceFront(const double Fz) const
{
    return 0.5 * this->params_.kinematics.w_front * Fz;
}

inline double DynamicBicycleModel::GetDownForceRear(const double Fz) const
{
    return 0.5 * (1 - this->params_.kinematics.w_front) * Fz;
}

inline DynamicBicycleModel::BodyState DynamicBicycleModel::F(const BodyState &x, double delta,
                                                             double Fx, double FyF, double FyR) const
{
    const double FyF_tot = 2 * FyF;
    const double FyR_tot = 2 * FyR;
    const double v_x = std::max(1.0, x.v_x);

    BodyState x_dot{};

    x_dot.x = std::cos(x.yaw) * x.v_x - std::sin(x.yaw) * x.v_y;
    x_dot.y = std::sin(x.yaw) * x.v_x + std::cos(x.yaw) * x.v_y;
    x_dot.yaw = x.r_z;

    x_dot.v_x = (x.r_z * x.v_y) + (Fx - std::sin(delta) * FyF_tot) / this->params_.inertia.m;
    x_dot.v_y = ((std::cos(delta) * FyF_tot) + FyR_tot) / this->params_.inertia.m - (x.r_z * v_x);
    x_dot.r_z = (std::cos(delta) * FyF_tot * this->params_.kinematics.l_F -
                 FyR_tot * this->params_.kinematics.l_R) /
                this->params_.inertia.I_z;

    return x_dot;
}

inline DynamicBicycleModel::BodyState DynamicBicycleModel::FKinCorrection(
    const BodyState &x_in, const BodyState &x_state, double delta, double Fx, double dt) const
{
    BodyState x = x_in;
    const double v_x_dot = Fx / this->params_.inertia.m;
    const double v = std::hypot(x_state.v_x, x_state.v_y);
    const double v_blend = 0.5 * (v - 1.5);
    const double blend = std::fmax(std::fmin(1.0, v_blend), 0.0);

    x.v_x = blend * x.v_x + (1.0 - blend) * (x_state.v_x + dt * v_x_dot);

    const double v_y = std::tan(delta) * x.v_x * this->params_.kinematics.l_R /
                       this->params_.kinematics.l;
    const double r = std::tan(delta) * x.v_x / this->params_.kinematics.l;

    x.v_y = blend * x.v_y + (1.0 - blend) * v_y;
    x.r_z = blend * x.r_z + (1.0 - blend) * r;
    return x;
}

inline void DynamicBicycleModel::FillDebugSnapshot(RacecarDebugSnapshot &snapshot) const
{
    // 单轨模型：前轮同转角、四轮同轮速（自行车模型的轮速近似 vx/r）
    const double wheelSpeed =
        this->params_.tire.radius > 0.0 ? this->state_.v_x / this->params_.tire.radius : 0.0;

    RacecarWheel wheel = this->wheelState_;
    wheel.front_left.steering_angle = this->steerCmd_;
    wheel.front_right.steering_angle = this->steerCmd_;
    wheel.rear_left.steering_angle = 0.0;
    wheel.rear_right.steering_angle = 0.0;
    wheel.front_left.wheel_speed = wheelSpeed;
    wheel.front_right.wheel_speed = wheelSpeed;
    wheel.rear_left.wheel_speed = wheelSpeed;
    wheel.rear_right.wheel_speed = wheelSpeed;
    snapshot.wheel_state = wheel;

    // EUFS 是 axle 级合力，这里拆到四轮仅作调试展示
    snapshot.tire_forces.front_left.longitudinal_force = this->fxBody_ / 4.0;
    snapshot.tire_forces.front_right.longitudinal_force = this->fxBody_ / 4.0;
    snapshot.tire_forces.rear_left.longitudinal_force = this->fxBody_ / 4.0;
    snapshot.tire_forces.rear_right.longitudinal_force = this->fxBody_ / 4.0;
    snapshot.tire_forces.front_left.lateral_force = this->fyFront_ / 2.0;
    snapshot.tire_forces.front_right.lateral_force = this->fyFront_ / 2.0;
    snapshot.tire_forces.rear_left.lateral_force = this->fyRear_ / 2.0;
    snapshot.tire_forces.rear_right.lateral_force = this->fyRear_ / 2.0;
}
