#pragma once

#include <functional>

#include "hps_gazebo/racecar/RacecarData.hpp"

// 控制器抽象层：
// - RacecarCorePlugin 只依赖这一层接口做初始化、Update 和位姿写回；
// - 具体实现可选择传统控制器（classic，内部委托单一 VehicleModel）
//   或神经模型旁路（neural-model）。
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
};
