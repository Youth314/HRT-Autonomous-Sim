#pragma once

#include "hps_gazebo/racecar/RacecarData.hpp"
#include "hps_gazebo/racecar/datastruct/RacecarDynamics.hpp"
#include "hps_gazebo/racecar/datastruct/RacecarWheel.hpp"
#include "hps_gazebo/racecar/control/dynamics/VehicleWrench.hpp"
#include "hps_gazebo/racecar/control/dynamics/forces/ForceModel.hpp"
#include "hps_gazebo/racecar/control/dynamics/integrators/Integrator.hpp"

#include <memory>

// 动力学门面模型：
// - 将“力矩合成”（ForceModel）与“状态推进”（Integrator）组合起来；
// - 对上层保持与原先 DynamicsModel 一致的调用方式。
class DynamicsModel
{
public:
    using ApplyWrenchFunc = Integrator::ApplyWrenchFunc;
    using ReadDynamicsStateFunc = Integrator::ReadDynamicsStateFunc;

    virtual ~DynamicsModel() = default;
    
    void SetParams(const RacecarParams& params)
    {
        this->params = params;
        if(this->forceModel)
            this->forceModel->SetParams(this->params);
        if(this->integrator)
            this->integrator->SetParams(this->params);
    };

    void SetTireForces(const RacecarTire& tireForces)
    {
        this->tireForces = tireForces;
        if(this->forceModel)
            this->forceModel->SetTireForces(this->tireForces);
    };
    void SetWheelState(const RacecarWheel& wheelState)
    {
        this->wheelState = wheelState;
        if(this->forceModel)
            this->forceModel->SetWheelState(this->wheelState);
    };
    
    void SetDynamics(const RacecarDynamics& state)
    {
        this->dynamics = state;
        if(this->forceModel)
            this->forceModel->SetDynamics(this->dynamics);
        if(this->integrator)
            this->integrator->SetDynamics(this->dynamics);
    };
    const RacecarDynamics& GetDynamics() const { return this->dynamics; };

    void SetApplyWrenchFunc(const ApplyWrenchFunc &func)
    {
        this->applyWrenchFunc = func;
        if(this->integrator)
            this->integrator->SetApplyWrenchFunc(this->applyWrenchFunc);
    };
    void SetReadDynamicsStateFunc(const ReadDynamicsStateFunc &func)
    {
        this->readDynamicsStateFunc = func;
        if(this->integrator)
            this->integrator->SetReadDynamicsStateFunc(this->readDynamicsStateFunc);
    };

    void SetForceModel(std::unique_ptr<ForceModel> model)
    {
        this->forceModel = std::move(model);
        if(!this->forceModel)
            return;

        this->forceModel->SetParams(this->params);
        this->forceModel->SetDynamics(this->dynamics);
        this->forceModel->SetWheelState(this->wheelState);
        this->forceModel->SetTireForces(this->tireForces);
    }

    void SetIntegrator(std::unique_ptr<Integrator> model)
    {
        this->integrator = std::move(model);
        if(!this->integrator)
            return;

        this->integrator->SetParams(this->params);
        this->integrator->SetDynamics(this->dynamics);
        this->integrator->SetApplyWrenchFunc(this->applyWrenchFunc);
        this->integrator->SetReadDynamicsStateFunc(this->readDynamicsStateFunc);
    }
    
    virtual void Step(double dt)
    {
        if(!this->forceModel || !this->integrator)
            return;
        if(dt <= 0.0)
            return;

        const VehicleWrench wrench = this->forceModel->Compute();
        this->integrator->Integrate(dt, wrench);
        this->dynamics = this->integrator->GetDynamics();
    }

protected:
    RacecarParams params; // 车辆参数

    RacecarDynamics dynamics; // 当前车辆动力学状态
    RacecarWheel wheelState; // 当前轮状态
    RacecarTire tireForces; // 当前轮胎力

    ApplyWrenchFunc applyWrenchFunc; // 将 wrench 下发到仿真后端
    ReadDynamicsStateFunc readDynamicsStateFunc; // 从仿真后端回读状态

    std::unique_ptr<ForceModel> forceModel; // 力矩合成子模型
    std::unique_ptr<Integrator> integrator; // 积分子模型

};
