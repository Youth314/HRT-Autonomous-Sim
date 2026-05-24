#pragma once

#include <gz/sim/Entity.hh>
#include <gz/sim/System.hh>
#include <gz/plugin/Register.hh>

#include <gz/sim/Model.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/transport.hh>

#include <sdf/Element.hh>

#include <chrono>
#include <memory>
#include <mutex>
#include <string>

#include <yaml-cpp/node/node.h>
#include <yaml-cpp/yaml.h>

#include "hps_gazebo/racecar/RacecarData.hpp"
#include "hps_gazebo/racecar/control/IRacecarController.h"
#include "hps_gazebo/racecar/control/DebugSnapshotWriter.h"

class RacecarCorePlugin : public gz::sim::System,
                    public gz::sim::ISystemConfigure,
                    public gz::sim::ISystemPreUpdate
{
public:
    RacecarCorePlugin() = default;
    ~RacecarCorePlugin() override;

    void Configure(const gz::sim::Entity &entity,    // 挂载此插件的实体
                   const std::shared_ptr<const sdf::Element> &sdf,  // SDF 元素，用于读取参数
                   gz::sim::EntityComponentManager &ecm, // 实体的组件管理器，用于访问和修改实体的组件（如位置、速度等）
                   gz::sim::EventManager &eventMgr) override; // 事件管理器，用于注册和处理事件（如碰撞、传感器触发等）

    void PreUpdate(
        const gz::sim::UpdateInfo &info,
        gz::sim::EntityComponentManager &ecm) override;

private:
    gz::sim::Model model_;
    sdf::ElementPtr sdf_;

    std::string config_dir; // 配置文件目录
    YAML::Node yamlConfig; // YAML 配置节点
    std::string log_dir; // 日志根目录，来自环境变量 HPS_LOG_DIR

    // ========== 车辆状态控制 =========
    RacecarState currentRacecarState{RacecarState::UNLOADED}; // 当前车辆状态，初始为 UNLOADED
    mutable std::mutex stateMutex_; // 保护 currentRacecarState 的并发读写
    void OnStateMsg(const gz::msgs::StringMsg &msg); // 处理状态消息的回调函数
    gz::transport::Node::Publisher racecar_event_pub_; // 发布事件信息的发布者
    void PublishEvent(const RacecarEvent &event); // 发布事件的函数
    void HandleRacecarState(const gz::sim::UpdateInfo &info,
                            gz::sim::EntityComponentManager &ecm); // 处理车辆状态的函数
    // 各状态的处理函数
    void OnUnloaded();
    void OnInitialize(const gz::sim::UpdateInfo &info,
                      gz::sim::EntityComponentManager &ecm);
    void OnReady();
    void OnDriving(const gz::sim::UpdateInfo &info,
                   gz::sim::EntityComponentManager &ecm);
    void OnCompleted();
    void OnEBS();

    // ========== transport 节点通信 =========
    std::shared_ptr<gz::transport::Node> node_;
    void InitializeNode();
    
    // ========== 车辆控制器（持有状态、参数、命令、动力学模型） =========
    std::unique_ptr<IRacecarController> controller;
    mutable std::mutex controllerMutex_; // 保护 controller 的并发访问
    RacecarDynamics initialDynamics; // 车辆的初始状态
    std::string controllerMode_{"classic"}; // 控制器模式：classic / neural-model
    std::string dynamicsModelType_{"DefaultDynamicsModel"}; // 当前动力学模型类型
    bool physicsDynamicsEnabled_{false}; // 是否启用 Gazebo 物理动力学后端
    gz::sim::Entity physicsLinkEntity_{gz::sim::kNullEntity}; // 物理动力学施力目标 link
    gz::sim::EntityComponentManager *activeEcm_{nullptr}; // 当前仿真步可用的 ECM（用于注入回调）
    void LoadInitialDynamics(); // 读取配置并加载初始状态
    bool GetDebugSnapshotEnabledFromLaunch() const; // 从 launch.yaml 读取 debug snapshot 启用开关
    void InitializeController(gz::sim::EntityComponentManager &ecm);
    void OnCmdMsg(const gz::msgs::Twist &msg); // 处理控制命令的回调函数
    void OnSetPoseMsg(const gz::msgs::Pose &msg); // 处理设置位姿的回调函数
    void ApplyPendingSetPose(gz::sim::EntityComponentManager &ecm); // 在仿真主线程执行待处理位姿设置
    std::chrono::steady_clock::duration lastSimTime{-1}; // 上一次更新的仿真时间，用于计算增量时间 dt
    mutable std::mutex setPoseMutex_; // 保护待处理位姿命令
    bool hasPendingSetPose_{false}; // 是否有待处理位姿命令
    RacecarDynamics pendingSetPoseDynamics_; // 待处理位姿（速度/角速度字段会被清零）

    // ========== Debug Snapshot =========
    DebugSnapshotWriter debugSnapshotWriter_;
    
    // ========== 其他工具函数 =========
    // 设置车辆位姿
    void SetPose(gz::sim::EntityComponentManager &ecm,
                 const gz::sim::Entity &ent,
                 const RacecarDynamics &dynamics);
    // 给控制器的位姿写回函数（内部复用 SetPose）
    void SetPoseFromController(const RacecarDynamics &dynamics);
    // 物理施力函数（gazebo 物理引擎模式下使用）
    void ApplyWrenchToPhysics(const VehicleWrench &wrench);
    // 状态读回函数（gazebo 物理引擎模式下使用）
    bool ReadDynamicsFromPhysics(RacecarDynamics &state);

};

// 用于注册插件的宏
IGNITION_ADD_PLUGIN(
    RacecarCorePlugin,
    gz::sim::System,
    gz::sim::ISystemConfigure,
    gz::sim::ISystemPreUpdate
)
