#pragma once

#include <functional>
#include <memory>

#include "hps_gazebo/racecar/RacecarData.hpp"
#include "hps_gazebo/racecar/control/dynamics/DynamicsModel.hpp"
#include "hps_gazebo/racecar/control/executors/ExecutorModel.hpp"
#include "hps_gazebo/racecar/control/tires/TireModel.hpp"

// 控制器抽象层：
// - RacecarCorePlugin 只依赖这一层接口做初始化、Update 和位姿写回；
// - 具体实现可选择传统物理链（classic）或神经模型旁路（neural-model）。
class IRacecarController
{
public:
    using SetPoseFunc = std::function<void(const RacecarDynamics &)>;

    virtual ~IRacecarController() = default;

    virtual void Init(const RacecarParams params,
                      const RacecarDynamics initialDynamics,
                      const RacecarWheel initialWheelState = {}) = 0;
    virtual void Reset(const RacecarDynamics &initialDynamics,
                       const RacecarWheel &initialWheelState = {}) = 0;

    virtual void SetControlCmd(const ControlCommand &cmd) = 0;
    virtual void Update(double dt) = 0;
    virtual const RacecarDebugSnapshot &GetLastStepSnapshot() const = 0;

    virtual void SetPoseWritebackFunc(const SetPoseFunc &setPoseFunc) = 0;

    // 传统物理链的可选装配接口；neural-model 实现可忽略。
    virtual void SetExecutorModel(std::unique_ptr<ExecutorModel> model)
    {
        (void)model;
    }

    virtual void SetTireModel(std::unique_ptr<TireModel> model)
    {
        (void)model;
    }

    virtual void SetDynamicsModel(std::unique_ptr<DynamicsModel> model)
    {
        (void)model;
    }

    virtual void SetDynamicsRuntimeCallbacks(const DynamicsModel::ApplyWrenchFunc &applyWrenchFunc,
                                             const DynamicsModel::ReadDynamicsStateFunc &readStateFunc)
    {
        (void)applyWrenchFunc;
        (void)readStateFunc;
    }
};
