#pragma once

#include "hps_gazebo/racecar/RacecarData.hpp"
#include "hps_gazebo/racecar/datastruct/RacecarWheel.hpp"
#include "hps_gazebo/racecar/datastruct/RacecarDynamics.hpp"

class TireModel
{
public:
    virtual ~TireModel() = default;

    void SetParams(const RacecarParams& params) { this->params = params; }

    void SetWheelState(const RacecarWheel& wheelState) { this->wheelState = wheelState; }
    void SetDynamics(const RacecarDynamics& dynamics) { this->dynamics = dynamics; }

    const RacecarTire& GetTireForces() const { return this->tireForces; }

    virtual void Step(double dt)
    {
        (void)dt;
    }

protected:
    RacecarParams params; // 车辆参数

    RacecarWheel wheelState; // 当前轮状态
    RacecarDynamics dynamics; // 当前整车状态
    RacecarTire tireForces; // 当前轮胎力

};