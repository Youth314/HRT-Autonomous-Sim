#pragma once

#include "has_gazebo/racecar/RacecarData.hpp"

// 整车模型接口：控制链唯一的多态接缝。
// 一个实现 = 一种完整的车辆行为，内部要不要分执行器/轮胎/动力学段落、
// 要不要子步进、步长多细，都是实现自己的私事，不对外暴露。
// 约定：
// - Step 用生效命令（已经过控制器的命令延迟线）把内部状态推进 dt；
// - Reset 必须把内部积分状态、缓存一并清空；
// - FillDebugSnapshot 只填自己有的中间量（轮状态、轮胎力等），
//   没有的字段保持零值，保证调试 CSV 列稳定。
class VehicleModel
{
public:
    virtual ~VehicleModel() = default;

    virtual void SetParams(const RacecarParams &params) = 0;

    // 复位到初始状态
    virtual void Reset(const RacecarDynamics &initialDynamics,
                       const RacecarWheel &initialWheelState = {}) = 0;

    // 用生效命令推进 dt
    virtual void Step(const ControlCommand &cmd, double dt) = 0;

    // 当前整车状态
    virtual const RacecarDynamics &GetDynamics() const = 0;

    // 填充调试快照中模型内部的中间量；默认什么都不填
    virtual void FillDebugSnapshot(RacecarDebugSnapshot &snapshot) const
    {
        (void)snapshot;
    }
};
