#include "hps_gazebo/racecar/control/RacecarModelFactory.h"

#include <gz/common/Console.hh>

#include <functional>
#include <unordered_map>

#include "hps_gazebo/racecar/control/dynamics/models/DefaultDynamicsModel.hpp"
#include "hps_gazebo/racecar/control/dynamics/models/GazeboPhysicsDynamicsModel.hpp"
#include "hps_gazebo/racecar/control/executors/models/ArchermannExecutorModel.hpp"
#include "hps_gazebo/racecar/control/executors/models/BicycleExecutorModel.hpp"
#include "hps_gazebo/racecar/control/tires/models/DefaultTireModel.hpp"

namespace
{
using ExecutorCreator = std::function<std::unique_ptr<ExecutorModel>()>;
using TireCreator = std::function<std::unique_ptr<TireModel>()>;
using DynamicsCreator = std::function<std::unique_ptr<DynamicsModel>()>;

// 执行器模型注册表。后续新增模型时，在这里增加映射即可。
const std::unordered_map<std::string, ExecutorCreator> &ExecutorRegistry()
{
    static const std::unordered_map<std::string, ExecutorCreator> registry = {
        {"BicycleExecutorModel", [] { return std::make_unique<BicycleExecutorModel>(); }},
        {"ArchermannExecutorModel", [] { return std::make_unique<ArchermannExecutorModel>(); }},
    };
    return registry;
}

// 轮胎模型注册表。
const std::unordered_map<std::string, TireCreator> &TireRegistry()
{
    static const std::unordered_map<std::string, TireCreator> registry = {
        {"DefaultTireModel", [] { return std::make_unique<DefaultTireModel>(); }},
    };
    return registry;
}

// 动力学模型注册表。
const std::unordered_map<std::string, DynamicsCreator> &DynamicsRegistry()
{
    static const std::unordered_map<std::string, DynamicsCreator> registry = {
        {"DefaultDynamicsModel", [] { return std::make_unique<DefaultDynamicsModel>(); }},
        {"GazeboPhysicsDynamicsModel", [] { return std::make_unique<GazeboPhysicsDynamicsModel>(); }},
    };
    return registry;
}
} // namespace

std::unique_ptr<ExecutorModel> RacecarModelFactory::CreateExecutorModel(const std::string &modelType)
{
    const auto &registry = ExecutorRegistry();
    const auto found = registry.find(modelType);
    if(found != registry.end())
        return found->second();

    ignwarn << "Unknown executor_model type: " << modelType
            << ", falling back to BicycleExecutorModel." << std::endl;
    return registry.at("BicycleExecutorModel")();
}

std::unique_ptr<TireModel> RacecarModelFactory::CreateTireModel(const std::string &modelType)
{
    const auto &registry = TireRegistry();
    const auto found = registry.find(modelType);
    if(found != registry.end())
        return found->second();

    ignwarn << "Unknown tire_model type: " << modelType
            << ", falling back to DefaultTireModel." << std::endl;
    return registry.at("DefaultTireModel")();
}

std::unique_ptr<DynamicsModel> RacecarModelFactory::CreateDynamicsModel(const std::string &modelType)
{
    const auto &registry = DynamicsRegistry();
    const auto found = registry.find(modelType);
    if(found != registry.end())
        return found->second();

    ignwarn << "Unknown dynamics_model type: " << modelType
            << ", falling back to DefaultDynamicsModel." << std::endl;
    return registry.at("DefaultDynamicsModel")();
}
