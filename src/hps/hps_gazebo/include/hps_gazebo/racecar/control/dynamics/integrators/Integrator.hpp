#pragma once

#include "hps_gazebo/racecar/RacecarData.hpp"
#include "hps_gazebo/racecar/control/dynamics/VehicleWrench.hpp"

#include <functional>

// 积分器接口：
// 输入整车等效 wrench 和时间步长，推进整车状态。
class Integrator
{
public:
    using ApplyWrenchFunc = std::function<void(const VehicleWrench &)>;
    using ReadDynamicsStateFunc = std::function<bool(RacecarDynamics &)>;

    virtual ~Integrator() = default;

    void SetParams(const RacecarParams &params) { this->params = params; }
    void SetDynamics(const RacecarDynamics &state) { this->dynamics = state; }
    const RacecarDynamics &GetDynamics() const { return this->dynamics; }

    void SetApplyWrenchFunc(const ApplyWrenchFunc &func) { this->applyWrenchFunc = func; }
    void SetReadDynamicsStateFunc(const ReadDynamicsStateFunc &func) { this->readDynamicsStateFunc = func; }

    virtual void Integrate(double dt, const VehicleWrench &wrench) = 0;

protected:
    RacecarParams params;
    RacecarDynamics dynamics;
    ApplyWrenchFunc applyWrenchFunc;
    ReadDynamicsStateFunc readDynamicsStateFunc;
};

