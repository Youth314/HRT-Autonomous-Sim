#pragma once

#include "hps_gazebo/racecar/RacecarData.hpp"
#include "hps_gazebo/racecar/datastruct/RacecarWheel.hpp"
#include "hps_gazebo/racecar/datastruct/RacecarCommand.hpp"

class ExecutorModel
{
public:
    virtual ~ExecutorModel() = default;

    void SetParams(const RacecarParams& params) { this->params = params; }
    
    void SetControlCmd(const ControlCommand& cmd) { this->controlCmd = cmd; }

    void SetWheelState(const RacecarWheel& wheelState) { this->wheelState = wheelState; }
    const RacecarWheel& GetWheelState() const { return this->wheelState; }

    virtual void Step(double dt)
    {
        (void)dt;
    }

protected:
    ControlCommand controlCmd; // 上层控制指令
    RacecarWheel wheelState; // 当前轮状态
    RacecarParams params; // 车辆参数
};