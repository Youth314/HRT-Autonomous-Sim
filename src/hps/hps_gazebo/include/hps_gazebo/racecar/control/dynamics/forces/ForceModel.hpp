#pragma once

#include "hps_gazebo/racecar/RacecarData.hpp"
#include "hps_gazebo/racecar/control/dynamics/VehicleWrench.hpp"

// 力模型接口：
// 输入当前轮胎力、轮状态和整车状态，输出整车等效 wrench（世界系）。
class ForceModel
{
public:
    virtual ~ForceModel() = default;

    void SetParams(const RacecarParams &params) { this->params = params; }
    void SetTireForces(const RacecarTire &tireForces) { this->tireForces = tireForces; }
    void SetWheelState(const RacecarWheel &wheelState) { this->wheelState = wheelState; }
    void SetDynamics(const RacecarDynamics &state) { this->dynamics = state; }

    virtual VehicleWrench Compute() = 0;

protected:
    RacecarParams params;
    RacecarDynamics dynamics;
    RacecarWheel wheelState;
    RacecarTire tireForces;
};

