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

#include <yaml-cpp/node/node.h>
#include <yaml-cpp/yaml.h>

#include "hps_gazebo/racecar/RacecarData.hpp"
#include "hps_gazebo/racecar/control/RacecarController.h"

class RacecarCorePlugin : public gz::sim::System,
                    public gz::sim::ISystemConfigure,
                    public gz::sim::ISystemPreUpdate
{
public:
    RacecarCorePlugin() = default;
    ~RacecarCorePlugin() override = default;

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
    
    // ========== 车辆状态控制 =========
    enum class RacecarState : std::uint8_t // 车辆状态
    {
        UNLOADED = 0,       // 未加载：初始状态，等待模型加载
        INITIALIZING = 1,   // 初始化中：正在进行系统检查和准备，包括加载车辆位姿到起点，重置计时器等
        READY = 2,          // 准备就绪：系统准备完成，等待开始指令
        DRIVING = 3,        // 正在驾驶：车辆正在行驶中
        COMPLETED = 4,      // 完赛：正常完成赛项
        EBS = 5,            // 紧急制动：正在执行紧急制动
    };

    enum class RacecarEvent : std::uint8_t // 车辆事件
    {
        LOADED = 0,         // 加载事件：模型加载完成（从 UNLOADED 到 LOADED）
        INITIALIZED = 1,    // 初始化完成事件：触发准备就绪状态（从 INITIALIZING 到 READY）
        START = 2,          // 开始事件：触发车辆开始行驶（从 READY 到 DRIVING）
        COMPLETE = 3,       // 完成事件：触发完赛状态（从 DRIVING 到 COMPLETED）
        EBS_TRIGGERED = 4,  // 紧急制动事件：触发紧急制动状态（从 DRIVING 到 EBS）
        RESET = 5,          // 重置事件：触发重置状态（从 EBS 或 COMPLETED 到 INITIALIZING）
    };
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
    std::unique_ptr<RacecarController> controller;
    mutable std::mutex controllerMutex_; // 保护 controller 的并发访问
    RacecarDynamics initialDynamics; // 车辆的初始状态
    void LoadInitialDynamics(); // 读取配置并加载初始状态
    void InitializeController(gz::sim::EntityComponentManager &ecm);
    void OnCmdMsg(const gz::msgs::Twist &msg); // 处理控制命令的回调函数
    std::chrono::steady_clock::duration lastSimTime{-1}; // 上一次更新的仿真时间，用于计算增量时间 dt
    
    // ========== 其他工具函数 =========
    // 设置车辆位姿
    void SetPose(gz::sim::EntityComponentManager &ecm,
                 const gz::sim::Entity &ent,
                 const RacecarDynamics &dynamics);

};

// 用于注册插件的宏
IGNITION_ADD_PLUGIN(
    RacecarCorePlugin,
    gz::sim::System,
    gz::sim::ISystemConfigure,
    gz::sim::ISystemPreUpdate
)
