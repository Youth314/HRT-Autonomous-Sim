#pragma once

#include <memory>

#include "hps_gazebo/racecar/control/dynamics/DynamicsModel.hpp"
#include "hps_gazebo/racecar/control/dynamics/forces/models/DefaultForceModel.hpp"
#include "hps_gazebo/racecar/control/dynamics/integrators/models/DefaultIntegrator.hpp"

// 默认动力学门面：DefaultForceModel + DefaultIntegrator
class DefaultDynamicsModel : public DynamicsModel
{
public:
    DefaultDynamicsModel()
    {
        this->SetForceModel(std::make_unique<DefaultForceModel>());
        this->SetIntegrator(std::make_unique<DefaultIntegrator>());
    }

    virtual ~DefaultDynamicsModel() = default;
};

