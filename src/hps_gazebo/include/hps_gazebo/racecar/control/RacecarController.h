#pragma once

#include "hps_gazebo/racecar/RacecarData.hpp"
#include "hps_gazebo/racecar/control/executors/ExecutorModel.hpp"
#include "hps_gazebo/racecar/control/tires/TireModel.hpp"
#include "hps_gazebo/racecar/control/dynamics/DynamicsModel.hpp"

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
class RacecarController
{
public:
    // 外部写回位姿的回调类型：controller 调用它把最新 dynamics 通知给仿真层
    using SetPoseFunc = std::function<void(const RacecarDynamics &)>;
    using SnapshotFunc = std::function<void(const RacecarDebugSnapshot &)>;

    // 初始化，包括传入车辆参数，初始位姿，四轮状态等
    void Init(const RacecarParams params, const RacecarDynamics initialDynamics, const RacecarWheel initialWheelState = {})
    {
        this->params = params;
        this->Reset(initialDynamics, initialWheelState);
        
        this->initialized = true;
    }

    // 重置（位姿）
    void Reset(const RacecarDynamics &initialDynamics, const RacecarWheel &initialWheelState = {})
    {
        this->dynamics = initialDynamics;
        this->wheelState = initialWheelState;
        this->tireForces = {};

        ControlCommand resetCmd; // 重置控制指令为全零（安全起见，确保重置时不受之前指令的影响）
        {
            std::lock_guard<std::mutex> lock(this->controlCmdMutex);
            this->controlCmd = {};
            resetCmd = this->controlCmd;
        }

        if(this->executorModel)
        {
            this->executorModel->SetControlCmd(resetCmd);
            this->executorModel->SetWheelState(this->wheelState);
        }
        if(this->tireModel)
        {
            this->tireModel->SetWheelState(this->wheelState);
            this->tireModel->SetDynamics(this->dynamics);
        }
        if(this->dynamicsModel)
        {
            this->dynamicsModel->SetWheelState(this->wheelState);
            this->dynamicsModel->SetTireForces(this->tireForces);
            this->dynamicsModel->SetDynamics(this->dynamics);
        }
    }

    // 设置执行器模型
    void SetExecutorModel(std::unique_ptr<ExecutorModel> model);
    // 设置轮胎模型
    void SetTireModel(std::unique_ptr<TireModel> model);
    // 设置动力学模型
    void SetDynamicsModel(std::unique_ptr<DynamicsModel> model);

    // 设置控制指令（控制命令回调时调用此函数）
    void SetControlCmd(const ControlCommand &cmd)
    {
        std::lock_guard<std::mutex> lock(this->controlCmdMutex);
        this->controlCmd = cmd;
    }

    // 每帧调用，计算状态更新并通过 setPoseFunc 写回位姿
    void Update(double dt, const SetPoseFunc &setPoseFunc, const SnapshotFunc &snapshotFunc = nullptr);

private:
    bool initialized = false;

    RacecarParams params; // 车辆参数

    RacecarDynamics dynamics; // 当前车辆动力学状态
    RacecarWheel wheelState; // 当前轮胎状态
    RacecarTire tireForces; // 当前轮胎力

    ControlCommand controlCmd; // 上层控制指令
    std::mutex controlCmdMutex;

    std::unique_ptr<ExecutorModel> executorModel; // 执行器模型
    std::unique_ptr<TireModel> tireModel; // 轮胎模型
    std::unique_ptr<DynamicsModel> dynamicsModel; // 动力学模型

};
