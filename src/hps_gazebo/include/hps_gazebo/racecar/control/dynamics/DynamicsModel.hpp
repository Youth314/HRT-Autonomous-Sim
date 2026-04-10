#pragma once

#include "hps_gazebo/racecar/RacecarData.hpp"
#include "hps_gazebo/racecar/datastruct/RacecarDynamics.hpp"
#include "hps_gazebo/racecar/datastruct/RacecarWheel.hpp"

// 抽象动力学模型接口，定义了车辆动力学模型的基本功能和接口，具体的动力学模型（如单轨模型、双轨模型等）将继承此接口并实现其方法
class DynamicsModel
{
public:
    virtual ~DynamicsModel() = default;
    
    void SetParams(const RacecarParams& params) { this->params = params; };

    void SetTireForces(const RacecarTire& tireForces) { this->tireForces = tireForces; };
    void SetWheelState(const RacecarWheel& wheelState) { this->wheelState = wheelState; };
    
    void SetDynamics(const RacecarDynamics& state) { this->dynamics = state; };
    const RacecarDynamics& GetDynamics() const { return this->dynamics; };
    
    virtual void Step(double dt)
    {
        (void)dt;
    }

protected:
    RacecarParams params; // 车辆参数

    RacecarDynamics dynamics; // 当前车辆动力学状态
    RacecarWheel wheelState; // 当前轮状态
    RacecarTire tireForces; // 当前轮胎力

};