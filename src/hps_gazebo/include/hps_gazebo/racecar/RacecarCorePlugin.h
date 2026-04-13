#pragma once

#include <gz/sim/Entity.hh>
#include <gz/sim/System.hh>
#include <gz/plugin/Register.hh>

#include <gz/sim/Model.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/transport.hh>

#include <sdf/Element.hh>

#include <chrono>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>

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
    std::string log_dir; // 日志根目录，来自环境变量 HPS_LOG_DIR
    YAML::Node yamlConfig; // YAML 配置节点
    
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
    std::unique_ptr<RacecarController> controller;
    mutable std::mutex controllerMutex_; // 保护 controller 的并发访问
    RacecarDynamics initialDynamics; // 车辆的初始状态
    void LoadInitialDynamics(); // 读取配置并加载初始状态
    void InitializeController(gz::sim::EntityComponentManager &ecm);
    void OnCmdMsg(const gz::msgs::Twist &msg); // 处理控制命令的回调函数
    std::chrono::steady_clock::duration lastSimTime{-1}; // 上一次更新的仿真时间，用于计算增量时间 dt

    // ========== Debug Snapshot =========
    bool debugSnapshotEnabled_{false};                   // 是否启用 CSV 调试快照
    std::string debugSnapshotOutputDir_{"./debug_snapshots"}; // CSV 输出目录，默认相对当前运行目录
    std::string debugSnapshotOutputName_{""};           // CSV 文件名；为空时自动生成时间戳文件名
    std::uint64_t debugSnapshotDecimation_{1};          // 抽样倍率，1 表示每步都记
    std::uint64_t debugSnapshotMaxRows_{200000};        // 最大记录行数，达到后自动停止继续写
    std::uint64_t debugSnapshotMaxFileSizeBytes_{200ULL * 1024ULL * 1024ULL}; // 最大文件大小，默认 200 MB
    bool debugSnapshotFlushEveryStep_{true};            // 是否每步 flush，便于实时观察但会降低性能
    std::uint64_t debugSnapshotStepCounter_{0};         // 从开启记录后开始计步，用于抽样
    std::uint64_t debugSnapshotWrittenRows_{0};         // 已写入的有效数据行数（不含表头）
    std::ofstream debugSnapshotStream_;                 // CSV 输出流
    void InitializeDebugSnapshot();
    void CloseDebugSnapshot();
    // 将单帧调试快照展开成扁平 CSV 行；该函数只负责序列化，不参与仿真计算。
    void WriteDebugSnapshot(const gz::sim::UpdateInfo &info,
                            const RacecarDebugSnapshot &snapshot,
                            RacecarState state);
    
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
