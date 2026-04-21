#pragma once

#include <memory>

#include "hps_gazebo/racecar/control/dynamics/DynamicsModel.hpp"
#include "hps_gazebo/racecar/control/dynamics/forces/models/DefaultForceModel.hpp"
#include "hps_gazebo/racecar/control/dynamics/integrators/models/GazeboPhysicsIntegrator.hpp"

// Gazebo 物理动力学门面：DefaultForceModel + GazeboPhysicsIntegrator
class GazeboPhysicsDynamicsModel : public DynamicsModel
{
public:
    GazeboPhysicsDynamicsModel()
    {
        this->SetForceModel(std::make_unique<DefaultForceModel>());
        this->SetIntegrator(std::make_unique<GazeboPhysicsIntegrator>());
    }

    virtual ~GazeboPhysicsDynamicsModel() = default;
};

