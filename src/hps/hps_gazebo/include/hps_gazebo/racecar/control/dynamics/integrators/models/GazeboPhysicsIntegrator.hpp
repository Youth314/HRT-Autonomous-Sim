#pragma once

#include "hps_gazebo/racecar/control/dynamics/integrators/Integrator.hpp"

// Gazebo 物理积分器：
// - 将上层给出的 wrench 下发给 Gazebo 物理引擎；
// - 从 Gazebo 读回真实状态作为积分结果。
class GazeboPhysicsIntegrator : public Integrator
{
public:
    void Integrate(double dt, const VehicleWrench &wrench) override
    {
        if(dt <= 0.0)
            return;
        if(this->applyWrenchFunc)
        {
            this->applyWrenchFunc(wrench);
        }
        if(this->readDynamicsStateFunc)
        {
            RacecarDynamics updatedState = this->dynamics;
            if(this->readDynamicsStateFunc(updatedState))
            {
                this->dynamics = updatedState;
            }
        }
    }
};

