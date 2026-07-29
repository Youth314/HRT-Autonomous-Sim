#pragma once

#include "hps_gazebo/racecar/RacecarData.hpp"
#include "hps_gazebo/racecar/control/IRacecarController.h"

#include <functional>
#include <memory>
#include <mutex>

// 这个类主要负责处理车辆的控制逻辑，包括接收控制指令、根据车辆模型计算状态更新并通过回调写回位姿等
// 使用说明：
// 1. 先通过 Init 初始化，传入车辆参数、初始位姿和轮状态等
// 2. 再通过 SetExecutorModel/SetTireModel/SetDynamicsModel 设置模型
// 3. 每帧调用 Update，传入时间步长和写回位姿的回调函数，计算状态更新并通过回调写回位姿
// 4. 在控制指令回调时调用 SetControlCmd 设置最新的控制指令
// 5. 可以随时调用 Reset 重置位姿
// 6. 可选：通过 SetCommandDelay 设置执行器命令延迟（秒），默认 0 表示无延迟
class RacecarController : public IRacecarController
{
public:
    // 初始化，包括传入车辆参数，初始位姿，四轮状态等
    void Init(const RacecarParams params, const RacecarDynamics initialDynamics, const RacecarWheel initialWheelState = {}) override;

    // 重置（位姿）
    void Reset(const RacecarDynamics &initialDynamics, const RacecarWheel &initialWheelState = {}) override;

    // 设置执行器模型
    void SetExecutorModel(std::unique_ptr<ExecutorModel> model) override;
    // 设置轮胎模型
    void SetTireModel(std::unique_ptr<TireModel> model) override;
    // 设置动力学模型
    void SetDynamicsModel(std::unique_ptr<DynamicsModel> model) override;
    // 设置执行器命令延迟（秒），转发给执行器模型；更换执行器模型时会自动同步
    void SetCommandDelay(double delay);
    // 注入位姿写回回调（一次注册，多次复用）
    void SetPoseWritebackFunc(const SetPoseFunc &setPoseFunc) override;
    // 为动力学模型注入仿真后端回调（用于物理引擎模式）
    void SetDynamicsRuntimeCallbacks(const DynamicsModel::ApplyWrenchFunc &applyWrenchFunc,
                                     const DynamicsModel::ReadDynamicsStateFunc &readStateFunc) override;

    // 设置控制指令（控制命令回调时调用此函数）
    void SetControlCmd(const ControlCommand &cmd) override;

    // 每帧调用，计算状态更新并按已注册回调写回位姿
    void Update(double dt) override;

    // 获取最近一次 Update 生成的调试快照（只读）
    const RacecarDebugSnapshot &GetLastStepSnapshot() const override;

private:
    bool initialized = false;

    RacecarParams params; // 车辆参数

    RacecarDynamics dynamics; // 当前车辆动力学状态
    RacecarWheel wheelState; // 当前轮胎状态
    RacecarTire tireForces; // 当前轮胎力
    RacecarDebugSnapshot lastStepSnapshot; // 最近一步的完整快照（用于调试输出）

    ControlCommand controlCmd; // 上层控制指令
    std::mutex controlCmdMutex;

    std::unique_ptr<ExecutorModel> executorModel; // 执行器模型
    std::unique_ptr<TireModel> tireModel; // 轮胎模型
    std::unique_ptr<DynamicsModel> dynamicsModel; // 动力学模型
    SetPoseFunc setPoseWritebackFunc; // 位姿写回回调（由仿真层注入）
    double commandDelay = 0.0; // 执行器命令延迟（秒）

};
