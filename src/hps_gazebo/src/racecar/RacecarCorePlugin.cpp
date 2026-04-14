#include "hps_gazebo/racecar/RacecarCorePlugin.h"
// 需要包含具体动力学模型的头文件，以便在 Configure 中实例化
#include "hps_gazebo/racecar/control/executors/models/BicycleModel.hpp"
#include "hps_gazebo/racecar/control/executors/models/ArchermannModel.hpp"
#include "hps_gazebo/racecar/control/tires/models/DefaultModel.hpp"
#include "hps_gazebo/racecar/control/dynamics/models/DefaultModel.hpp"

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <ignition/msgs/empty.pb.h>
#include <ignition/msgs/twist.pb.h>

#include <memory>
#include <cstdlib>
#include <cmath>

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

}

void RacecarCorePlugin::LoadInitialDynamics()
{
    // 读取初始位姿
    double start_y = yamlConfig["track"]["start_pose"]["y"].as<double>();
    double start_x = yamlConfig["track"]["start_pose"]["x"].as<double>();
    double start_z = yamlConfig["track"]["start_pose"]["z"].as<double>();
    double start_roll = yamlConfig["track"]["start_pose"]["roll"].as<double>();
    double start_pitch = yamlConfig["track"]["start_pose"]["pitch"].as<double>();
    double start_yaw = yamlConfig["track"]["start_pose"]["yaw"].as<double>();
    // 给 controller 设置初始状态
    this->initialDynamics.x = start_x;
    this->initialDynamics.y = start_y;
    this->initialDynamics.z = start_z;
    this->initialDynamics.roll = start_roll;
    this->initialDynamics.pitch = start_pitch;
    this->initialDynamics.yaw = start_yaw;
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

    // 从环境变量读取配置文件目录参数并将配置文件加载到 YAML Node中
    const char* config_dir_env = std::getenv("HPS_CONFIG_DIR");
    if (config_dir_env) {
        this->config_dir = std::string(config_dir_env);
        std::string launch_config_path = this->config_dir + std::string("/launch.yaml");
        ignmsg << "Loading launch configuration from: " << launch_config_path << std::endl;
        yamlConfig = YAML::LoadFile(launch_config_path);
    } else {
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

    // 初始化调试快照写入器
    this->debugSnapshotWriter_.Configure(this->sdf_, this->log_dir);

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
    
    this->controller = std::make_unique<RacecarController>();

    // 按 controller 的调用约定：Init -> SetModels -> Update
    this->controller->Init(params, this->initialDynamics);

    // 2、创建并注入执行器模型
    {
        std::unique_ptr<ExecutorModel> executorModel;
        std::string executorType = "DefaultExecutorModel";
        if(sdf_->HasElement("executor_model"))
        {
            executorType = sdf_->Get<std::string>("executor_model");
        }

        if(executorType == "BicycleExecutorModel")
        {
            executorModel = std::make_unique<BicycleExecutorModel>();
        }
        else if(executorType == "ArchermannExecutorModel")
        {
            executorModel = std::make_unique<ArchermannExecutorModel>();
        }
        else
        {
            ignwarn << "Unknown executor_model type: " << executorType
                    << ", falling back to DefaultExecutorModel." << std::endl;
            executorModel = std::make_unique<BicycleExecutorModel>();
        }
        this->controller->SetExecutorModel(std::move(executorModel));
    }

    // 3、创建并注入轮胎模型
    {
        std::unique_ptr<TireModel> tireModel;
        std::string tireType = "DefaultTireModel";
        if(sdf_->HasElement("tire_model"))
        {
            tireType = sdf_->Get<std::string>("tire_model");
        }

        if(tireType == "DefaultTireModel" || tireType == "DefaultModel")
        {
            tireModel = std::make_unique<DefaultTireModel>();
        }
        else
        {
            ignwarn << "Unknown tire_model type: " << tireType
                    << ", falling back to DefaultTireModel." << std::endl;
            tireModel = std::make_unique<DefaultTireModel>();
        }
        this->controller->SetTireModel(std::move(tireModel));
    }

    // 4、设置车辆初始位姿
    this->controller->Reset(this->initialDynamics);
    // 将模型位姿设置为初始状态
    SetPose(ecm, model_.Entity(), initialDynamics);

    // 5、创建并注入动力学模型
    {
        std::unique_ptr<DynamicsModel> dynModel;
        std::string modelType = "DefaultDynamicsModel";
        if(sdf_->HasElement("dynamics_model"))
        {
            modelType = sdf_->Get<std::string>("dynamics_model");
        }
        if(modelType == "DefaultDynamicsModel")
        {
            dynModel = std::make_unique<DefaultDynamicsModel>();
        }
        else
        {
            ignwarn << "Unknown dynamics_model type: " << modelType
                    << ", falling back to DefaultDynamicsModel." << std::endl;
            dynModel = std::make_unique<DefaultDynamicsModel>();
        }
        this->controller->SetDynamicsModel(std::move(dynModel));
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

        auto entity = this->model_.Entity();
        this->controller->Update(dt,
            [this, &ecm, entity](const RacecarDynamics &state)
            {
                SetPose(ecm, entity, state);
            });
        
        // 2. 获取最新的调试快照并保存到 snapshot 变量中
        snapshot = this->controller->GetLastStepSnapshot();
    }

    // 3. 读 snapshot 并写入调试快照 CSV
    this->debugSnapshotWriter_.Write(info, snapshot, stateSnapshot);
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

void RacecarCorePlugin::SetPose(gz::sim::EntityComponentManager &ecm,
            const gz::sim::Entity &ent,
            const RacecarDynamics &state)
{
    // 使用命名空间别名简化代码
    using gz::sim::components::Pose;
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
    
    // 写入位姿
    if (auto *comp = ecm.Component<Pose>(ent)) { // 如果已经有 Pose 组件则直接更新数据
        comp->Data() = gzPose;
    } else { // 如果没有组件则创建一个新的 Pose 组件
        ecm.CreateComponent(ent, Pose(gzPose));
    }

    // 设置组件状态为 OneTimeChange，表示这是一次性的改变，仿真引擎会在处理完这个更新周期后重置这个状态
    ecm.SetChanged(ent, Pose::typeId, ComponentState::OneTimeChange);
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
