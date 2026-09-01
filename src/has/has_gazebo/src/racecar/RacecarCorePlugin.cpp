#include "has_gazebo/racecar/RacecarCorePlugin.h"

#include <has_core/common/LaunchConfig.hpp>
#include <has_core/common/TrackProvider.hpp>

#include "has_gazebo/racecar/control/RacecarModelFactory.h"
#include "has_gazebo/racecar/control/models/DynamicBicycleModel.hpp"
#include "has_gazebo/racecar/control/models/NeuralModel.h"

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/sim/components/PoseCmd.hh>
#include <ignition/msgs/empty.pb.h>
#include <ignition/msgs/pose.pb.h>
#include <ignition/msgs/twist.pb.h>

#include <yaml-cpp/yaml.h>

#include <ament_index_cpp/get_package_prefix.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>

#include <memory>
#include <cstdlib>
#include <cmath>
#include <functional>
#include <limits>

namespace
{
// 按模型名解析默认配置文件路径（相对于 has_description 的 package share）。
// 返回空表示该模型没有默认配置文件（如 NeuralModel，参数内联在 SDF 中）。
std::string ResolveDefaultVehicleModelConfig(const std::string &vehicleType)
{
    if(vehicleType == "DynamicBicycleModel")
        return "config/vehicle_models/dynamic_bicycle.yaml";
    if(vehicleType == "PacejkaFourWheelModel")
        return "config/vehicle_models/pacejka_four_wheel.yaml";
    return "";
}

// 从模型配置文件加载 RacecarParams 型模型参数（如 PacejkaFourWheelModel）。
// 键名与 RacecarParams 字段一一对应（snake_case）；只覆盖文件中存在的键，
// 其余保持入参值。几何参数不在此加载（几何来自 SDF，同时驱动物理模型）。
bool LoadRacecarParamsFromYaml(const std::string &path, RacecarParams &params)
{
    YAML::Node cfg;
    try
    {
        cfg = YAML::LoadFile(path);
    }
    catch(const std::exception &e)
    {
        ignwarn << "LoadRacecarParamsFromYaml: failed to load " << path << ": " << e.what()
                << std::endl;
        return false;
    }

    bool any = false;
    const auto set = [&cfg, &any](const char *key, double &field) {
        if(cfg[key])
        {
            field = cfg[key].as<double>();
            any = true;
        }
    };

    set("mass", params.mass);
    set("yaw_inertia", params.yaw_inertia);
    set("gravity", params.gravity);
    set("front_axle_load_ratio", params.front_axle_load_ratio);
    set("height_cog", params.height_COG);
    set("max_steering_angle", params.max_steering_angle);
    set("max_steering_angle_rate", params.max_steering_angle_rate);
    set("max_steering_angle_acceleration", params.max_steering_angle_acceleration);
    set("max_wheel_speed", params.max_wheel_speed);
    set("max_wheel_acceleration", params.max_wheel_acceleration);
    set("max_wheel_deceleration", params.max_wheel_deceleration);
    set("tire_pacejka_b", params.tire_pacejka_b);
    set("tire_pacejka_c", params.tire_pacejka_c);
    set("tire_pacejka_d", params.tire_pacejka_d);
    set("tire_pacejka_e", params.tire_pacejka_e);
    set("tire_load_sensitivity", params.tire_load_sensitivity);
    set("aero_drag_coeff", params.aero_drag_coeff);
    set("aero_downforce_coeff", params.aero_downforce_coeff);

    if(cfg["ackermann_steering"])
    {
        params.ackermann_steering = cfg["ackermann_steering"].as<bool>();
        any = true;
    }

    return any;
}
} // namespace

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
    // 初始位姿统一经 TrackProvider 获取（world 系，start_pose 优先级见 has_core common/README.md）
    has::common::TrackProvider track_provider;
    const auto [ok, error] = track_provider.Load();
    if (!ok)
    {
        ignerr << "Failed to load track data for initial pose: " << error << std::endl;
        return;
    }

    const has::common::Pose start_pose = track_provider.GetStartPose(has::common::Frame::World);
    double start_roll = 0.0;
    double start_pitch = 0.0;
    double start_yaw = 0.0;
    has::common::RPYFromQuat(start_pose.orientation, start_roll, start_pitch, start_yaw);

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
    has::common::LaunchConfig launch;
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
    has::common::LaunchConfig launch;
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

    // 校验配置目录环境变量（launch.yaml 的具体解析由 has_core 的 LaunchConfig / TrackProvider 完成）
    if (std::getenv("HAS_CONFIG_DIR") == nullptr) {
        ignwarn << "Environment variable HAS_CONFIG_DIR not set." << std::endl;
    }

    const char* log_dir_env = std::getenv("HAS_LOG_DIR");
    if (log_dir_env) {
        this->log_dir = std::string(log_dir_env);
    } else {
        ignwarn << "Environment variable HAS_LOG_DIR not set, debug logs will fall back to current working directory." << std::endl;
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

    // 读取车辆状态相关配置（完赛 / EBS 触发与制动参数，launch.yaml vehicle_state 节）
    LoadVehicleStateConfig();

    // 缓存赛道中线（完赛回绕 / 偏离赛道检测的数据基础）
    ReloadCenterline();

    // 初始化检测状态
    ResetDetectionState();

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
        this->initialDynamicsLoaded_.store(false);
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
    params.tire_load_sensitivity           = sdf_->Get<double>("tire_load_sensitivity",   params.tire_load_sensitivity).first;
    // 是否启用 Ackermann 左右轮转向几何（四轮模型使用）
    params.ackermann_steering              = sdf_->Get<bool>("ackermann_steering",        params.ackermann_steering).first;

    // 命令延迟（秒）仅来自 launch.yaml 的 command_delay。
    const double commandDelay = this->GetCommandDelayFromLaunch();
    ignmsg << "Command delay from launch.yaml command_delay: " << commandDelay << " s" << std::endl;

    // 2、选择整车模型：NeuralModel / DynamicBicycleModel 需要额外配置，在这里单独装配；
    // 其余无参模型统一走工厂注册表。
    const std::string vehicleType = this->sdf_->Get<std::string>("vehicle_model", "PacejkaFourWheelModel").first;
    // 当前模型的参数配置文件（每个模型自持，见 has_description/config/vehicle_models/）。
    // 为空时按模型名自动解析默认路径（config/vehicle_models/<模型>.yaml）。
    std::string vehicleModelConfig = this->sdf_->Get<std::string>("vehicle_model_config", "").first;
    if(vehicleModelConfig.empty())
    {
        const std::string rel = ResolveDefaultVehicleModelConfig(vehicleType);
        if(!rel.empty())
        {
            try
            {
                vehicleModelConfig =
                    ament_index_cpp::get_package_share_directory("has_description") + "/" + rel;
            }
            catch(const ament_index_cpp::PackageNotFoundError &e)
            {
                ignwarn << "Cannot resolve has_description share for default model config: "
                        << e.what() << std::endl;
            }
        }
    }
    if(!vehicleModelConfig.empty())
    {
        ignmsg << "vehicle_model=" << vehicleType << ", vehicle_model_config="
               << vehicleModelConfig << std::endl;
    }

    std::unique_ptr<VehicleModel> vehicleModel;
    if(vehicleType == "NeuralModel")
    {
        NeuralModel::Options options;
        options.bundle_dir = this->sdf_->Get<std::string>("neural_bundle_dir", "").first;
        options.model_path = this->sdf_->Get<std::string>("neural_model_path", "").first;
        options.config_path = this->sdf_->Get<std::string>("neural_model_config_path", "").first;
        options.python_executable = this->sdf_->Get<std::string>("neural_python_executable", "python3").first;
        options.history_length = this->sdf_->Get<unsigned int>("neural_history_length", 10u).first;
        vehicleModel = std::make_unique<NeuralModel>(options);
    }
    else if(vehicleType == "DynamicBicycleModel")
    {
        // 自持参数模型：必须给出配置文件路径
        if(vehicleModelConfig.empty())
        {
            ignerr << "vehicle_model=DynamicBicycleModel requires <vehicle_model_config>, "
                   << "falling back to PacejkaFourWheelModel." << std::endl;
            vehicleModel = RacecarModelFactory::CreateVehicleModel("PacejkaFourWheelModel");
        }
        else
        {
            vehicleModel = std::make_unique<DynamicBicycleModel>(vehicleModelConfig);
        }
    }
    else
    {
        vehicleModel = RacecarModelFactory::CreateVehicleModel(vehicleType);

        // 无参模型（如 PacejkaFourWheelModel）：若配置了模型配置文件，则从其中
        // 加载动力学参数覆盖 SDF 基线（几何仍来自 SDF，见 racecar.yaml 注释）
        if(!vehicleModelConfig.empty())
        {
            RacecarParams loaded = params;
            if(LoadRacecarParamsFromYaml(vehicleModelConfig, loaded))
            {
                params = loaded;
            }
            else
            {
                ignwarn << "Failed to load vehicle_model_config: " << vehicleModelConfig
                        << ", keeping SDF params." << std::endl;
            }
        }
    }

    // 3、装配控制器
    auto racecarController = std::make_unique<RacecarController>();
    racecarController->Init(params, this->initialDynamics);
    racecarController->SetCommandDelay(commandDelay);
    racecarController->SetVehicleModel(std::move(vehicleModel));
    racecarController->Reset(this->initialDynamics);
    SetPose(ecm, model_.Entity(), initialDynamics);

    racecarController->SetPoseWritebackFunc(
        std::bind(&RacecarCorePlugin::SetPoseFromController, this, std::placeholders::_1));

    this->controller = std::move(racecarController);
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

    // RESET 后重读 launch.yaml，以最新 track.start_pose 为复位基准
    // （运行中点击「随机化初始位姿」覆写 launch.yaml 后，RESET 回到新位姿）。
    // 仅本次 INITIALIZING 首次读一次，避免每帧重复做文件 I/O。
    if (!this->initialDynamicsLoaded_.exchange(true))
    {
        LoadInitialDynamics();
    }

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

    // 复位检测状态（完赛计数 / 偏离计时 / 触发标志），与"回到起点"语义一致
    ResetDetectionState();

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

    // 4. 赛道检测（完赛回绕 / 偏离赛道 EBS）：基于本帧推进后的动力学
    UpdateTrackDetection(info, snapshot.dynamics);
}

void RacecarCorePlugin::LoadVehicleStateConfig()
{
    // 经 LaunchConfig 读取 launch.yaml 的 vehicle_state 节（用户配置）。
    // 参考 command_delay 等既有配置的读取方式；缺键/读失败回退默认值。
    has::common::LaunchConfig launch;
    const auto [ok, error] = launch.Load();
    if(!ok)
    {
        ignwarn << "Failed to load launch.yaml (" << error
                << "), using vehicle_state defaults." << std::endl;
        return;
    }

    this->vehicleStateConfig_.finish_lap_count =
        launch.ValueOr<int>({"vehicle_state", "finish", "lap_count"},
                            this->vehicleStateConfig_.finish_lap_count);
    this->vehicleStateConfig_.finish_start_line_radius_m =
        launch.ValueOr<double>({"vehicle_state", "finish", "start_line_radius_m"},
                               this->vehicleStateConfig_.finish_start_line_radius_m);
    this->vehicleStateConfig_.ebs_off_track_enabled =
        launch.ValueOr<bool>({"vehicle_state", "ebs", "off_track_enabled"},
                             this->vehicleStateConfig_.ebs_off_track_enabled);
    this->vehicleStateConfig_.ebs_off_track_threshold_m =
        launch.ValueOr<double>({"vehicle_state", "ebs", "off_track_threshold_m"},
                               this->vehicleStateConfig_.ebs_off_track_threshold_m);
    this->vehicleStateConfig_.ebs_off_track_hysteresis_s =
        launch.ValueOr<double>({"vehicle_state", "ebs", "off_track_hysteresis_s"},
                               this->vehicleStateConfig_.ebs_off_track_hysteresis_s);
    this->vehicleStateConfig_.ebs_deceleration_mps2 =
        launch.ValueOr<double>({"vehicle_state", "ebs", "deceleration_mps2"},
                               this->vehicleStateConfig_.ebs_deceleration_mps2);
    this->vehicleStateConfig_.completed_deceleration_mps2 =
        launch.ValueOr<double>({"vehicle_state", "completed", "deceleration_mps2"},
                               this->vehicleStateConfig_.completed_deceleration_mps2);

    ignmsg << "vehicle_state config: finish.lap_count=" << this->vehicleStateConfig_.finish_lap_count
           << ", finish.start_line_radius_m=" << this->vehicleStateConfig_.finish_start_line_radius_m
           << ", ebs.off_track_enabled=" << (this->vehicleStateConfig_.ebs_off_track_enabled ? "true" : "false")
           << ", ebs.off_track_threshold_m=" << this->vehicleStateConfig_.ebs_off_track_threshold_m
           << ", ebs.off_track_hysteresis_s=" << this->vehicleStateConfig_.ebs_off_track_hysteresis_s
           << ", ebs.deceleration_mps2=" << this->vehicleStateConfig_.ebs_deceleration_mps2
           << ", completed.deceleration_mps2=" << this->vehicleStateConfig_.completed_deceleration_mps2
           << std::endl;
}

void RacecarCorePlugin::ReloadCenterline()
{
    // 赛道中线统一经 TrackProvider（track.json 唯一信源），采样间距 1m：
    // 闭环赛道约数百采样点，DRIVING 每帧线性扫描开销可忽略。
    constexpr double kCenterlineSpacingM = 1.0;

    has::common::TrackProvider track_provider;
    const auto [ok, error] = track_provider.Load();
    if(!ok)
    {
        ignwarn << "Failed to load track data for centerline: " << error << std::endl;
        this->centerlinePoints_.clear();
        return;
    }

    const has::common::CenterLine centerline =
        track_provider.SampleCenterLine(kCenterlineSpacingM, has::common::Frame::World);
    this->centerlinePoints_ = centerline.points;
    this->centerlineClosed_ = centerline.closed;
    this->centerlineLength_ =
        this->centerlinePoints_.empty() ? 0.0 : this->centerlinePoints_.back().s;

    if(this->centerlinePoints_.size() < 2)
    {
        ignwarn << "Centerline has too few points, finish / off-track detection disabled." << std::endl;
        this->centerlinePoints_.clear();
        return;
    }
    ignmsg << "Centerline sampled: " << this->centerlinePoints_.size() << " pts, length "
           << this->centerlineLength_ << " m, closed=" << (this->centerlineClosed_ ? "true" : "false")
           << std::endl;
}

void RacecarCorePlugin::ResetDetectionState()
{
    this->lastCenterlineS_ = -1.0;
    this->lapWraps_ = 0;
    this->finishTriggered_ = false;
    this->offTrackSince_ = std::chrono::steady_clock::duration{-1};
    this->offTrackTriggered_ = false;
}

void RacecarCorePlugin::UpdateTrackDetection(const gz::sim::UpdateInfo &info,
                                             const RacecarDynamics &dynamics)
{
    // 中心线不可用（无路径/采样失败）时静默降级：完赛与偏离检测均不生效
    if(this->centerlinePoints_.size() < 2)
        return;

    // 1. 最近采样点：线性扫描（点列等弧长，间距 1m，点数 ~ 赛道周长）
    size_t nearestIdx = 0;
    double bestDist2 = std::numeric_limits<double>::max();
    for(size_t i = 0; i < this->centerlinePoints_.size(); ++i)
    {
        const double dx = dynamics.x - this->centerlinePoints_[i].x;
        const double dy = dynamics.y - this->centerlinePoints_[i].y;
        const double dist2 = dx * dx + dy * dy;
        if(dist2 < bestDist2)
        {
            bestDist2 = dist2;
            nearestIdx = i;
        }
    }
    const double distToCenter = std::sqrt(bestDist2);
    const double s = this->centerlinePoints_[nearestIdx].s; // 当前最近点弧长

    // 2. 偏离赛道检测 -> EBS_TRIGGERED
    //    （开关由 launch.yaml vehicle_state.ebs.off_track_enabled 控制）
    if(this->vehicleStateConfig_.ebs_off_track_enabled && !this->offTrackTriggered_)
    {
        if(distToCenter > this->vehicleStateConfig_.ebs_off_track_threshold_m)
        {
            if(this->offTrackSince_.count() < 0)
                this->offTrackSince_ = info.simTime;
            const double duration =
                std::chrono::duration<double>(info.simTime - this->offTrackSince_).count();
            if(duration >= this->vehicleStateConfig_.ebs_off_track_hysteresis_s)
            {
                ignmsg << "Off-track detected: " << distToCenter
                       << " m from centerline (> " << this->vehicleStateConfig_.ebs_off_track_threshold_m
                       << " m for " << duration << " s), triggering EBS." << std::endl;
                PublishEvent(RacecarEvent::EBS_TRIGGERED);
                this->offTrackTriggered_ = true; // 状态传播期间防重复触发（Reset 时恢复）
            }
        }
        else
        {
            this->offTrackSince_ = std::chrono::steady_clock::duration{-1};
        }
    }

    // 3. 完赛检测：闭环回绕判定（当前为占位算法）
    // TODO(vehicle-state): 回绕判定为占位实现，后续替换为正式完赛判定算法（如
    //   终点线跨越 + 累计进度约束），替换时同步更新 docs/design/vehicle-state-machine.md。
    if(this->centerlineClosed_ && !this->finishTriggered_)
    {
        if(this->lastCenterlineS_ >= 0.0)
        {
            const double delta = s - this->lastCenterlineS_;
            if(delta < -this->centerlineLength_ * 0.5)
            {
                // 回绕（跨过起点/终点线）。附加条件防误判：
                // 1) 车辆正在前进（排除倒车跨线）；
                // 2) 回绕位置距起点线（s=0 采样点）在配置半径内。
                const double forwardSpeed =
                    dynamics.x_vel * std::cos(dynamics.yaw) + dynamics.y_vel * std::sin(dynamics.yaw);
                const double dx0 = dynamics.x - this->centerlinePoints_.front().x;
                const double dy0 = dynamics.y - this->centerlinePoints_.front().y;
                const double distToStartLine = std::hypot(dx0, dy0);
                constexpr double kMinForwardSpeed = 0.5; // m/s
                if(forwardSpeed > kMinForwardSpeed &&
                   distToStartLine < this->vehicleStateConfig_.finish_start_line_radius_m)
                {
                    ++this->lapWraps_;
                    ignmsg << "Lap wrap detected: " << this->lapWraps_ << " / "
                           << this->vehicleStateConfig_.finish_lap_count << std::endl;
                    if(this->lapWraps_ >= this->vehicleStateConfig_.finish_lap_count)
                    {
                        ignmsg << "Race finished (" << this->lapWraps_ << " laps), publishing COMPLETE."
                               << std::endl;
                        PublishEvent(RacecarEvent::COMPLETE);
                        this->finishTriggered_ = true; // 状态传播期间防重复触发（Reset 时恢复）
                    }
                }
            }
        }
        this->lastCenterlineS_ = s;
    }
}

void RacecarCorePlugin::SetPoseFromController(const RacecarDynamics &dynamics)
{
    if(!this->activeEcm_)
        return;
    SetPose(*this->activeEcm_, this->model_.Entity(), dynamics);
}

void RacecarCorePlugin::OnCompleted()
{
    // 完赛：进入制动模式，按配置的平稳减速度停车（减速度小于 EBS，可配）。
    // Brake 幂等：本函数每帧被调用，重复请求只更新减速度，无副作用。
    std::lock_guard<std::mutex> lock(this->controllerMutex_);
    if(this->controller)
        this->controller->Brake(this->vehicleStateConfig_.completed_deceleration_mps2);
}

void RacecarCorePlugin::OnEBS()
{
    // 紧急制动：进入制动模式，按配置的最大减速度刹停（幂等，见 OnCompleted）。
    std::lock_guard<std::mutex> lock(this->controllerMutex_);
    if(this->controller)
        this->controller->Brake(this->vehicleStateConfig_.ebs_deceleration_mps2);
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
