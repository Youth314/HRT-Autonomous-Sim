#pragma once

#include <gz/sim/Entity.hh>
#include <gz/sim/System.hh>
#include <ignition/plugin/Register.hh>

#include <gz/sim/Model.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/transport.hh>

#include <sdf/Element.hh>

#include <gz/msgs/pose.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/msgs/twist.pb.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "has_core/common/PathSampler.hpp"
#include "has_gazebo/racecar/RacecarData.hpp"
#include "has_gazebo/racecar/control/RacecarController.h"
#include "has_gazebo/racecar/control/DebugSnapshotWriter.h"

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

    std::string log_dir; // 日志根目录，来自环境变量 HAS_LOG_DIR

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

    // ========== 赛道检测（完赛 / 偏离赛道 EBS） =========
    // launch.yaml vehicle_state 节配置（仅三项经 GUI/launch.yaml 可配，其余硬编码）：
    //   finish.lap_count、ebs.off_track_enabled、ebs.off_track_threshold_m
    // 见 .agents/docs/design/vehicle-state-machine.md 第 5 节。
    struct VehicleStateConfig
    {
        // 完赛：回绕计数达到 lap_count 判定完赛（GUI 可配，最小值 -1）；
        // lap_count <= 0 表示禁用完赛检测
        int finish_lap_count = 1;
        // 完赛：回绕瞬间距起点/终点线（s=0 采样点）的距离限（防误判，硬编码）
        double finish_start_line_radius_m = 10.0;
        // EBS：偏离赛道检测开关（GUI 可配）
        bool ebs_off_track_enabled = true;
        // EBS：偏离赛道阈值（距中线最近距离，m，GUI 可配）
        double ebs_off_track_threshold_m = 5.0;
        // EBS：持续超阈值时长才触发（防抖，s，硬编码）
        double ebs_off_track_hysteresis_s = 0.1;
        // EBS：紧急制动减速度（m/s²，硬编码）
        double ebs_deceleration_mps2 = 12.0;
        // 完赛：平稳停车减速度（m/s²，小于 EBS，硬编码）
        double completed_deceleration_mps2 = 4.0;
    };
    VehicleStateConfig vehicleStateConfig_; // vehicle_state 配置（Configure 时读取）
    void LoadVehicleStateConfig(); // 经 LaunchConfig 读取 launch.yaml 的 vehicle_state 节

    // 赛道中线等弧长采样缓存（采样间距见 kCenterlineSpacingM）
    std::vector<has::common::CenterLinePoint> centerlinePoints_;
    bool centerlineClosed_ = false; // 闭环（回绕检测的前提）
    double centerlineLength_ = 0.0; // 总长 = 最后采样点弧长
    void ReloadCenterline(); // 经 TrackProvider 采样中线并缓存（无路径时清空并降级禁用检测）
    void ResetDetectionState(); // RESET 语义：清空完赛计数 / 偏离计时 / 触发标志

    // 每帧赛道检测（仅 DRIVING）：完赛回绕判定 + 偏离赛道 EBS，数据来自本帧推进后的动力学
    void UpdateTrackDetection(const gz::sim::UpdateInfo &info,
                              const RacecarDynamics &dynamics);
    double lastCenterlineS_ = -1.0; // 上一帧最近点弧长（-1 = 未初始化）
    int lapWraps_ = 0; // 已完成圈数（回绕计数；复位清零）
    bool finishTriggered_ = false; // 已发布 COMPLETE（状态传播期间防重复触发）
    std::chrono::steady_clock::duration offTrackSince_{-1}; // 偏离开始时刻（-1 = 未超阈值）
    bool offTrackTriggered_ = false; // 已发布 EBS_TRIGGERED（防重复触发）

    // 圈数数据话题发布者：/sim/racecar_lap（gz.msgs.Int32 ↔ std_msgs/Int32 桥接），
    // 仅在回绕成功（圈数变化）与复位清零时发布
    gz::transport::Node::Publisher lap_pub_;
    void PublishLap(); // 发布当前已完成圈数（lapWraps_）

    // ========== transport 节点通信 =========
    std::shared_ptr<gz::transport::Node> node_;
    void InitializeNode();
    
    // ========== 车辆控制器（持有整车模型、状态、参数、命令） =========
    std::unique_ptr<RacecarController> controller;
    mutable std::mutex controllerMutex_; // 保护 controller 的并发访问
    RacecarDynamics initialDynamics; // 车辆的初始状态
    // 本次 INITIALIZING 是否已重读 initialDynamics（避免每帧重复读 launch.yaml）。
    // OnStateMsg 进入 INITIALIZING 时置 false，OnInitialize 首次重读后置 true。
    std::atomic<bool> initialDynamicsLoaded_{false};
    gz::sim::EntityComponentManager *activeEcm_{nullptr}; // 当前仿真步可用的 ECM（用于注入回调）
    void LoadInitialDynamics(); // 读取配置并加载初始状态
    bool GetDebugSnapshotEnabledFromLaunch() const; // 从 launch.yaml 读取 debug snapshot 启用开关
    double GetCommandDelayFromLaunch() const; // 从 launch.yaml 读取执行器命令延迟（秒）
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

};

// 用于注册插件的宏
IGNITION_ADD_PLUGIN(
    RacecarCorePlugin,
    gz::sim::System,
    gz::sim::ISystemConfigure,
    gz::sim::ISystemPreUpdate
)
