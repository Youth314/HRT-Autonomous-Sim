#include "hps_gazebo/racecar/RacecarCorePlugin.h"

#include <hps_core/common/LaunchConfig.hpp>
#include <hps_core/common/TrackProvider.hpp>

#include "hps_gazebo/racecar/control/NeuralModelController.h"
#include "hps_gazebo/racecar/control/RacecarController.h"
#include "hps_gazebo/racecar/control/RacecarModelFactory.h"

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/components/LinearVelocity.hh>
#include <gz/sim/components/AngularVelocity.hh>
#include <gz/sim/components/PoseCmd.hh>
#include <ignition/msgs/empty.pb.h>
#include <ignition/msgs/pose.pb.h>
#include <ignition/msgs/twist.pb.h>

#include <memory>
#include <cstdlib>
#include <cmath>
#include <functional>

RacecarCorePlugin::~RacecarCorePlugin()
{
    this->debugSnapshotWriter_.Close();
}

void RacecarCorePlugin::InitializeNode()
{
    this->node_ = std::make_shared<gz::transport::Node>();
    
    // 订阅状态信息
    this->node_->Subscribe("/core/racecar_state", &RacecarCorePlugin::OnStateMsg, this);

    // 发布事件信息的发布者
    this->racecar_event_pub_ = this->node_->Advertise<gz::msgs::StringMsg>("/sim/racecar_event");
    
    // 订阅控制命令
    this->node_->Subscribe("/algo/cmd", &RacecarCorePlugin::OnCmdMsg, this);

    // 订阅位姿命令
    this->node_->Subscribe("/core/set_pose", &RacecarCorePlugin::OnSetPoseMsg, this);
}

void RacecarCorePlugin::LoadInitialDynamics()
{
    // 初始位姿统一经 TrackProvider 获取（world 系，start_pose 优先级见 hps_core common/README.md）
    hps::common::TrackProvider track_provider;
    const auto [ok, error] = track_provider.Load();
    if (!ok)
    {
        ignerr << "Failed to load track data for initial pose: " << error << std::endl;
        return;
    }

    const hps::common::Pose start_pose = track_provider.GetStartPose(hps::common::Frame::World);
    double start_roll = 0.0;
    double start_pitch = 0.0;
    double start_yaw = 0.0;
    hps::common::RPYFromQuat(start_pose.orientation, start_roll, start_pitch, start_yaw);

    // 给 controller 设置初始状态
    this->initialDynamics.x = start_pose.position.x;
    this->initialDynamics.y = start_pose.position.y;
    this->initialDynamics.z = start_pose.position.z;
    this->initialDynamics.roll = start_roll;
    this->initialDynamics.pitch = start_pitch;
    this->initialDynamics.yaw = start_yaw;
}

bool RacecarCorePlugin::GetDebugSnapshotEnabledFromLaunch() const
{
    // 经 LaunchConfig 读取 launch.yaml 的 control_snapshot 开关。
    hps::common::LaunchConfig launch;
    const auto [ok, error] = launch.Load();
    if(!ok)
    {
        ignwarn << "Failed to load launch.yaml (" << error
                << "), debug snapshot disabled." << std::endl;
        return false;
    }

    if(!launch.Has({"control_snapshot"}))
    {
        ignwarn << "'control_snapshot' not found in launch.yaml, debug snapshot disabled."
                << std::endl;
        return false;
    }

    return launch.ValueOr<bool>({"control_snapshot"}, false);
}

double RacecarCorePlugin::GetCommandDelayFromLaunch() const
{
    // 经 LaunchConfig 读取 launch.yaml 的 command_delay（秒），缺省/读取失败均为 0（无延迟）。
    hps::common::LaunchConfig launch;
    const auto [ok, error] = launch.Load();
    if(!ok)
    {
        ignwarn << "Failed to load launch.yaml (" << error
                << "), command delay disabled (0.0)." << std::endl;
        return 0.0;
    }

    return launch.ValueOr<double>({"command_delay"}, 0.0);
}

void RacecarCorePlugin::Configure(const gz::sim::Entity &entity,
                                 const std::shared_ptr<const sdf::Element> &sdf,
                                 gz::sim::EntityComponentManager &ecm,
                                 gz::sim::EventManager &eventMgr)
{
    (void)eventMgr;
    (void)ecm;

    ignmsg << "RacecarCorePlugin loaded!" << std::endl;

    // 初始化成员变量
    this->model_ = gz::sim::Model(entity);
    this->sdf_ = sdf->Clone();
    
    // 初始化仿真时间
    this->lastSimTime = std::chrono::steady_clock::duration{-1};

    // 校验配置目录环境变量（launch.yaml 的具体解析由 hps_core 的 LaunchConfig / TrackProvider 完成）
    if (std::getenv("HPS_CONFIG_DIR") == nullptr) {
        ignwarn << "Environment variable HPS_CONFIG_DIR not set." << std::endl;
    }

    const char* log_dir_env = std::getenv("HPS_LOG_DIR");
    if (log_dir_env) {
        this->log_dir = std::string(log_dir_env);
    } else {
        ignwarn << "Environment variable HPS_LOG_DIR not set, debug logs will fall back to current working directory." << std::endl;
    }

    // 初始化 transport 节点通信
    InitializeNode();

        // 初始化调试快照写入器（开关仅来自 launch.yaml 的 control_snapshot）。
        const bool debugSnapshotEnabled = this->GetDebugSnapshotEnabledFromLaunch();
        ignmsg << "Debug snapshot enabled from launch.yaml control_snapshot: "
            << (debugSnapshotEnabled ? "true" : "false") << std::endl;
        this->debugSnapshotWriter_.Configure(this->sdf_, this->log_dir, debugSnapshotEnabled);

    // 读取初始位姿
    LoadInitialDynamics();

    // 设置初始状态
    this->currentRacecarState = RacecarState::UNLOADED;
    // 发布模型加载完成事件
    PublishEvent(RacecarEvent::LOADED);
}

void RacecarCorePlugin::OnStateMsg(const gz::msgs::StringMsg &msg)
{
    const std::string &state_str = msg.data();
    std::lock_guard<std::mutex> lock(this->stateMutex_);
    if (state_str == "UNLOADED") {
        this->currentRacecarState = RacecarState::UNLOADED;
    } else if (state_str == "INITIALIZING") {
        this->currentRacecarState = RacecarState::INITIALIZING;
    } else if (state_str == "READY") {
        this->currentRacecarState = RacecarState::READY;
    } else if (state_str == "DRIVING") {
        this->currentRacecarState = RacecarState::DRIVING;
    } else if (state_str == "COMPLETED") {
        this->currentRacecarState = RacecarState::COMPLETED;
    } else if (state_str == "EBS") {
        this->currentRacecarState = RacecarState::EBS;
    } else {
        ignwarn << "Unknown racecar state received: '" << state_str << "', keeping previous state." << std::endl;
    }
}

void RacecarCorePlugin::PublishEvent(const RacecarEvent &event)
{
    gz::msgs::StringMsg event_msg;
    event_msg.set_data(ToString(event));
    if(event_msg.data() == "UNKNOWN")
    {
        ignwarn << "Unknown racecar event: " << static_cast<int>(event) << std::endl;
        return;
    }
    this->racecar_event_pub_.Publish(event_msg);
}

void RacecarCorePlugin::HandleRacecarState(const gz::sim::UpdateInfo &info,
                                        gz::sim::EntityComponentManager &ecm)
{
    (void)info;

    RacecarState state;
    {
        std::lock_guard<std::mutex> lock(this->stateMutex_);
        state = this->currentRacecarState;
    }

    // 根据 currentRacecarState 的值执行不同的逻辑
    switch (state)
    {
        case RacecarState::UNLOADED:
        {
            OnUnloaded();
            break;
        }

        case RacecarState::INITIALIZING:
        {
            OnInitialize(info, ecm);
            break;
        }

        case RacecarState::READY:
        {
            OnReady();
            break;
        }

        case RacecarState::DRIVING:
        {
            OnDriving(info, ecm);
            break;
        }

        case RacecarState::COMPLETED:
        {
            OnCompleted();
            break;
        }

        case RacecarState::EBS:
        {
            OnEBS();
            break;
        }

        default:
            ignwarn << "Unknown Racecar state: " << static_cast<int>(state) << std::endl;
    }
}

void RacecarCorePlugin::InitializeController(gz::sim::EntityComponentManager &ecm)
{
    std::lock_guard<std::mutex> lock(this->controllerMutex_);

    if (this->controller)
        return;

    // 1、读取车辆参数并创建控制器
    RacecarParams params;
    params.cog_to_front_axle               = sdf_->Get<double>("COG_to_front_axle",      params.cog_to_front_axle).first;
    params.cog_to_rear_axle                = sdf_->Get<double>("COG_to_rear_axle",       params.cog_to_rear_axle).first;
    params.track_width                     = sdf_->Get<double>("track_width",             params.track_width).first;
    params.wheel_radius                    = sdf_->Get<double>("wheel_radius",            params.wheel_radius).first;
    params.max_steering_angle              = sdf_->Get<double>("max_steering_angle",      params.max_steering_angle).first;
    params.max_steering_angle_rate         = sdf_->Get<double>("max_steering_angle_rate", params.max_steering_angle_rate).first;
    params.max_steering_angle_acceleration = sdf_->Get<double>("max_steering_angle_acceleration", params.max_steering_angle_acceleration).first;
    params.max_wheel_speed                 = sdf_->Get<double>("max_wheel_speed",         params.max_wheel_speed).first;
    params.max_wheel_acceleration          = sdf_->Get<double>("max_wheel_acceleration",  params.max_wheel_acceleration).first;
    params.max_wheel_deceleration          = sdf_->Get<double>("max_wheel_deceleration",  params.max_wheel_deceleration).first;
    params.mass                            = sdf_->Get<double>("mass",                    params.mass).first;
    params.yaw_inertia                     = sdf_->Get<double>("yaw_inertia",             params.yaw_inertia).first;
    params.gravity                         = sdf_->Get<double>("gravity",                 params.gravity).first;
    params.front_axle_load_ratio           = sdf_->Get<double>("front_axle_load_ratio",   params.front_axle_load_ratio).first;
    params.height_COG                      = sdf_->Get<double>("height_COG",              params.height_COG).first;
    params.aero_drag_coeff                 = sdf_->Get<double>("aero_drag_coeff",         params.aero_drag_coeff).first;
    params.aero_downforce_coeff            = sdf_->Get<double>("aero_downforce_coeff",    params.aero_downforce_coeff).first;
    params.tire_pacejka_b                  = sdf_->Get<double>("tire_pacejka_b",          params.tire_pacejka_b).first;
    params.tire_pacejka_c                  = sdf_->Get<double>("tire_pacejka_c",          params.tire_pacejka_c).first;
    params.tire_pacejka_d                  = sdf_->Get<double>("tire_pacejka_d",          params.tire_pacejka_d).first;
    params.tire_pacejka_e                  = sdf_->Get<double>("tire_pacejka_e",          params.tire_pacejka_e).first;
    
    this->controllerMode_ = this->sdf_->Get<std::string>("controller_mode", "classic").first;

    // 执行器命令延迟（秒）仅来自 launch.yaml 的 command_delay，装配时下发给 classic 控制器。
    const double commandDelay = this->GetCommandDelayFromLaunch();
    ignmsg << "Command delay from launch.yaml command_delay: " << commandDelay << " s" << std::endl;

    // classic 模式保留现有 Executor -> Tire -> Dynamics 链路。
    if(this->controllerMode_ == "classic")
    {
        auto classicController = std::make_unique<RacecarController>();

        classicController->Init(params, this->initialDynamics);
        classicController->SetCommandDelay(commandDelay);

        const std::string executorType = this->sdf_->Get<std::string>("executor_model", "BicycleExecutorModel").first;
        classicController->SetExecutorModel(RacecarModelFactory::CreateExecutorModel(executorType));

        const std::string tireType = this->sdf_->Get<std::string>("tire_model", "DefaultTireModel").first;
        classicController->SetTireModel(RacecarModelFactory::CreateTireModel(tireType));

        classicController->Reset(this->initialDynamics);
        SetPose(ecm, model_.Entity(), initialDynamics);

        this->dynamicsModelType_ = this->sdf_->Get<std::string>("dynamics_model", "DefaultDynamicsModel").first;
        this->physicsDynamicsEnabled_ = (this->dynamicsModelType_ == "GazeboPhysicsDynamicsModel");
        classicController->SetDynamicsModel(RacecarModelFactory::CreateDynamicsModel(this->dynamicsModelType_));

        classicController->SetPoseWritebackFunc(
            std::bind(&RacecarCorePlugin::SetPoseFromController, this, std::placeholders::_1));

        this->controller = std::move(classicController);
    }
    else if(this->controllerMode_ == "neural-model")
    {
        this->physicsDynamicsEnabled_ = false;
        this->dynamicsModelType_ = "neural-model";

        NeuralModelController::Options options;
        options.bundle_dir = this->sdf_->Get<std::string>("neural_bundle_dir", "").first;
        options.model_path = this->sdf_->Get<std::string>("neural_model_path", "").first;
        options.config_path = this->sdf_->Get<std::string>("neural_model_config_path", "").first;
        options.python_executable = this->sdf_->Get<std::string>("neural_python_executable", "python3").first;
        options.history_length = this->sdf_->Get<unsigned int>("neural_history_length", 10u).first;

        auto neuralController = std::make_unique<NeuralModelController>(options);
        neuralController->Init(params, this->initialDynamics);
        neuralController->Reset(this->initialDynamics);
        neuralController->SetPoseWritebackFunc(
            std::bind(&RacecarCorePlugin::SetPoseFromController, this, std::placeholders::_1));
        this->controller = std::move(neuralController);

        SetPose(ecm, model_.Entity(), initialDynamics);
    }
    else
    {
        ignwarn << "Unknown controller_mode: " << this->controllerMode_
                << ", falling back to classic." << std::endl;
        this->controllerMode_ = "classic";
        auto classicController = std::make_unique<RacecarController>();
        classicController->Init(params, this->initialDynamics);
        classicController->SetCommandDelay(commandDelay);

        const std::string executorType = this->sdf_->Get<std::string>("executor_model", "BicycleExecutorModel").first;
        classicController->SetExecutorModel(RacecarModelFactory::CreateExecutorModel(executorType));

        const std::string tireType = this->sdf_->Get<std::string>("tire_model", "DefaultTireModel").first;
        classicController->SetTireModel(RacecarModelFactory::CreateTireModel(tireType));

        classicController->Reset(this->initialDynamics);
        SetPose(ecm, model_.Entity(), initialDynamics);

        this->dynamicsModelType_ = this->sdf_->Get<std::string>("dynamics_model", "DefaultDynamicsModel").first;
        this->physicsDynamicsEnabled_ = (this->dynamicsModelType_ == "GazeboPhysicsDynamicsModel");
        classicController->SetDynamicsModel(RacecarModelFactory::CreateDynamicsModel(this->dynamicsModelType_));
        classicController->SetPoseWritebackFunc(
            std::bind(&RacecarCorePlugin::SetPoseFromController, this, std::placeholders::_1));
        this->controller = std::move(classicController);
    }

    // Gazebo 物理动力学模式仅 classic controller 支持。
    if(this->physicsDynamicsEnabled_)
    {
        this->physicsLinkEntity_ = this->model_.CanonicalLink(ecm);
        if(this->physicsLinkEntity_ == gz::sim::kNullEntity) // 未找到 canonical link，无法启用物理动力学模式，回退到默认动力学模型并保持位姿写回功能
        {
            ignwarn << "GazeboPhysicsDynamicsModel enabled but canonical link not found, "
                    << "falling back to DefaultDynamicsModel." << std::endl;
            this->dynamicsModelType_ = "DefaultDynamicsModel";
            this->controller->SetDynamicsModel(RacecarModelFactory::CreateDynamicsModel(this->dynamicsModelType_));
            this->controller->SetPoseWritebackFunc(
                std::bind(&RacecarCorePlugin::SetPoseFromController, this, std::placeholders::_1));
            this->physicsDynamicsEnabled_ = false;
        }
        else
        {
            gz::sim::Link physicsLink(this->physicsLinkEntity_);
            physicsLink.EnableVelocityChecks(ecm, true);

            // 物理模式下禁用强写位姿，避免与物理引擎积分冲突。
            this->controller->SetPoseWritebackFunc(IRacecarController::SetPoseFunc{});

            // 物理动力学回调一次性注册：Step 内按需调用。
            this->controller->SetDynamicsRuntimeCallbacks(
                std::bind(&RacecarCorePlugin::ApplyWrenchToPhysics, this, std::placeholders::_1),
                std::bind(&RacecarCorePlugin::ReadDynamicsFromPhysics, this, std::placeholders::_1));
        }
    }
}

void RacecarCorePlugin::OnUnloaded()
{
    // 在 UNLOADED 状态下持续发布 LOADED 事件，直到状态变为 INITIALIZING
    PublishEvent(RacecarEvent::LOADED);
}

void RacecarCorePlugin::OnInitialize(const gz::sim::UpdateInfo &info,
                                    gz::sim::EntityComponentManager &ecm)
{
    (void)info;

    ignmsg << "Racecar is initializing..." << std::endl;
    
    // 初始化控制器
    InitializeController(ecm);

    // RESET 后会再次进入 INITIALIZING，此时 controller 已存在。
    // 因此在这里统一执行一次状态回位，确保模型回到起始位姿。
    {
        std::lock_guard<std::mutex> lock(this->controllerMutex_);
        if (this->controller)
        {
            this->controller->Reset(this->initialDynamics);
            this->controller->SetControlCmd({}); // 同步清空控制命令，避免 RESET 后残留命令影响起步
            SetPose(ecm, model_.Entity(), initialDynamics);
        }
    }
    this->lastSimTime = std::chrono::steady_clock::duration{-1};

    // 发布初始化完成事件
    PublishEvent(RacecarEvent::INITIALIZED);
}

void RacecarCorePlugin::OnReady()
{
    // ignmsg << "Racecar is ready!" << std::endl;
}

void RacecarCorePlugin::OnDriving(const gz::sim::UpdateInfo &info,
                                gz::sim::EntityComponentManager &ecm)
{
    // 仅在 DRIVING 状态消费外部位姿设置请求。
    ApplyPendingSetPose(ecm);

    // ============ 计算增量时间 dt ============
    if(this->lastSimTime.count() < 0)
    {
        this->lastSimTime = info.simTime;
        return;
    }
    double dt = std::chrono::duration<double>(info.simTime - this->lastSimTime).count();
    this->lastSimTime = info.simTime;
    // 防御性检查：dt 必须为正且合理
    if((dt <= 0.0 || dt > 1.0) && !info.paused) // 允许在仿真暂停时 dt 不合理，因为仿真引擎可能会停止时间更新
    {
        ignwarn << "Invalid dt: " << dt << ", skipping update" << std::endl;
        return;
    }
    // =======================================

    RacecarState stateSnapshot; // 在锁外定义一个局部变量来保存状态快照，避免长时间持锁
    {
        std::lock_guard<std::mutex> stateLock(this->stateMutex_);
        stateSnapshot = this->currentRacecarState;
    }
    RacecarDebugSnapshot snapshot; // 从 controller 获取的调试快照，包含当前状态、命令、轮胎力等信息，用于写入 CSV
    {
        // 1. 将动力学推进和位姿写回全部委托给 controller
        std::lock_guard<std::mutex> lock(this->controllerMutex_);
        if (!this->controller)
            return;
        // 更新当前仿真步的 ECM 句柄。
        this->activeEcm_ = &ecm;
        this->controller->Update(dt);
        this->activeEcm_ = nullptr;
        
        // 2. 获取最新的调试快照并保存到 snapshot 变量中
        snapshot = this->controller->GetLastStepSnapshot();
    }

    // 3. 读 snapshot 并写入调试快照 CSV
    this->debugSnapshotWriter_.Write(info, snapshot, stateSnapshot);
}

void RacecarCorePlugin::SetPoseFromController(const RacecarDynamics &dynamics)
{
    if(!this->activeEcm_)
        return;
    SetPose(*this->activeEcm_, this->model_.Entity(), dynamics);
}

void RacecarCorePlugin::ApplyWrenchToPhysics(const VehicleWrench &wrench)
{
    if(!this->activeEcm_)
        return;
    if(this->physicsLinkEntity_ == gz::sim::kNullEntity)
        return;

    const gz::sim::Link physicsLink(this->physicsLinkEntity_);
    physicsLink.AddWorldWrench(
        *this->activeEcm_,
        gz::math::Vector3d(wrench.force_x, wrench.force_y, wrench.force_z),
        gz::math::Vector3d(wrench.torque_x, wrench.torque_y, wrench.torque_z));
}

bool RacecarCorePlugin::ReadDynamicsFromPhysics(RacecarDynamics &state)
{
    if(!this->activeEcm_)
        return false;
    if(this->physicsLinkEntity_ == gz::sim::kNullEntity)
        return false;

    const auto *poseComp = this->activeEcm_->Component<gz::sim::components::Pose>(this->model_.Entity());
    if(!poseComp)
        return false;

    const gz::sim::Link physicsLink(this->physicsLinkEntity_);
    const auto linearVelOpt = physicsLink.WorldLinearVelocity(*this->activeEcm_);
    const auto angularVelOpt = physicsLink.WorldAngularVelocity(*this->activeEcm_);
    if(!linearVelOpt || !angularVelOpt)
        return false;

    const auto pose = poseComp->Data();
    const auto rot = pose.Rot();
    const auto &linearVel = *linearVelOpt;
    const auto &angularVel = *angularVelOpt;

    state.x = pose.Pos().X();
    state.y = pose.Pos().Y();
    state.z = pose.Pos().Z();
    state.roll = rot.Roll();
    state.pitch = rot.Pitch();
    state.yaw = rot.Yaw();
    state.x_vel = linearVel.X();
    state.y_vel = linearVel.Y();
    state.z_vel = linearVel.Z();
    state.roll_rate = angularVel.X();
    state.pitch_rate = angularVel.Y();
    state.yaw_rate = angularVel.Z();
    return true;
}

void RacecarCorePlugin::OnCompleted()
{
    // ignmsg << "Racecar has completed the course!" << std::endl;
}

void RacecarCorePlugin::OnEBS()
{
    // ignmsg << "Emergency Brake Activated!" << std::endl;
}

void RacecarCorePlugin::OnCmdMsg(const gz::msgs::Twist &msg)
{
    RacecarState state;
    {
        std::lock_guard<std::mutex> lock(this->stateMutex_);
        state = this->currentRacecarState;
    }

    if(state != RacecarState::DRIVING) // 仅在 DRIVING 状态下响应控制命令
        return;

    std::lock_guard<std::mutex> lock(this->controllerMutex_);
    if(!this->controller)
        return;
    // 转换量纲（角度制 -> 弧度制）并设置控制命令
    controller->SetControlCmd(ControlCommand(msg.linear().x(), msg.angular().z() * M_PI / 180.0));
}

void RacecarCorePlugin::OnSetPoseMsg(const gz::msgs::Pose &msg)
{
    // 回调线程仅缓存命令，由仿真主线程统一执行副作用（Reset/SetPose）。
    const double qx = msg.orientation().x();
    const double qy = msg.orientation().y();
    const double qz = msg.orientation().z();
    const double qw = msg.orientation().w();

    // 四元数转欧拉角（roll/pitch/yaw）。
    const double sinr_cosp = 2.0 * (qw * qx + qy * qz);
    const double cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy);
    const double roll = std::atan2(sinr_cosp, cosr_cosp);

    const double sinp = 2.0 * (qw * qy - qz * qx);
    const double pitch = (std::abs(sinp) >= 1.0) ? std::copysign(M_PI / 2.0, sinp) : std::asin(sinp);

    const double siny_cosp = 2.0 * (qw * qz + qx * qy);
    const double cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz);
    const double yaw = std::atan2(siny_cosp, cosy_cosp);

    RacecarDynamics target;
    target.x = msg.position().x();
    target.y = msg.position().y();
    target.z = msg.position().z();
    target.roll = roll;
    target.pitch = pitch;
    target.yaw = yaw;
    // 外部设置位姿时，速度/角速度清零，避免沿用旧动力学状态。
    target.x_vel = 0.0;
    target.y_vel = 0.0;
    target.z_vel = 0.0;
    target.roll_rate = 0.0;
    target.pitch_rate = 0.0;
    target.yaw_rate = 0.0;

    {
        std::lock_guard<std::mutex> lock(this->setPoseMutex_);
        this->pendingSetPoseDynamics_ = target;
        this->hasPendingSetPose_ = true;
    }
}

void RacecarCorePlugin::ApplyPendingSetPose(gz::sim::EntityComponentManager &ecm)
{
    RacecarDynamics target;
    bool hasPending = false;
    {
        std::lock_guard<std::mutex> lock(this->setPoseMutex_);
        if(this->hasPendingSetPose_)
        {
            target = this->pendingSetPoseDynamics_;
            this->hasPendingSetPose_ = false;
            hasPending = true;
        }
    }
    if(!hasPending)
        return;

    std::lock_guard<std::mutex> lock(this->controllerMutex_);
    if(!this->controller)
        return;

    this->controller->Reset(target);
    this->controller->SetControlCmd({}); // 回位后清空控制命令，避免残留输入立即扰动
    SetPose(ecm, this->model_.Entity(), target);
    this->lastSimTime = std::chrono::steady_clock::duration{-1}; // 避免下个 tick 出现异常 dt
}

void RacecarCorePlugin::SetPose(gz::sim::EntityComponentManager &ecm,
            const gz::sim::Entity &ent,
            const RacecarDynamics &state)
{
    // 使用命名空间别名简化代码
    using gz::sim::components::WorldPoseCmd;
    using gz::sim::components::LinearVelocity;
    using gz::sim::components::AngularVelocity;
    using gz::sim::ComponentState;

    // 将自定义的 pose 格式转为 gz 的 pose
    gz::math::Pose3d gzPose(
        state.x,
        state.y,
        state.z,
        state.roll,
        state.pitch,
        state.yaw
    );
    
    // 通过 WorldPoseCmd 下发一次性位姿命令（Fortress 官方组件接口）
    if(auto *cmd = ecm.Component<WorldPoseCmd>(ent))
    {
        cmd->Data() = gzPose;
    }
    else
    {
        ecm.CreateComponent(ent, WorldPoseCmd(gzPose));
    }
    ecm.SetChanged(ent, WorldPoseCmd::typeId, ComponentState::OneTimeChange);

    // 物理模式下，SetPose 后同步将 canonical link 速度清零，避免 reset/回位后沿用旧速度。
    if(this->physicsDynamicsEnabled_ && this->physicsLinkEntity_ != gz::sim::kNullEntity)
    {
        const gz::math::Vector3d zeroVec(0.0, 0.0, 0.0);
        if(auto *linearVel = ecm.Component<LinearVelocity>(this->physicsLinkEntity_))
        {
            linearVel->Data() = zeroVec;
        }
        else
        {
            ecm.CreateComponent(this->physicsLinkEntity_, LinearVelocity(zeroVec));
        }
        ecm.SetChanged(this->physicsLinkEntity_, LinearVelocity::typeId, ComponentState::OneTimeChange);

        if(auto *angularVel = ecm.Component<AngularVelocity>(this->physicsLinkEntity_))
        {
            angularVel->Data() = zeroVec;
        }
        else
        {
            ecm.CreateComponent(this->physicsLinkEntity_, AngularVelocity(zeroVec));
        }
        ecm.SetChanged(this->physicsLinkEntity_, AngularVelocity::typeId, ComponentState::OneTimeChange);
    }
}

void RacecarCorePlugin::PreUpdate(
    const gz::sim::UpdateInfo &info,
    gz::sim::EntityComponentManager &ecm)
{
    if(!this->model_.Valid(ecm))
        return;

    // 暂停时停止车辆更新
    if(info.paused)
        return;

    // 处理车辆状态
    HandleRacecarState(info, ecm);
}
