#include "has_gazebo/racecar/control/RacecarModelFactory.h"

#include "has_gazebo/gz_log.hpp"

#include <functional>
#include <unordered_map>

#include "has_gazebo/racecar/control/models/PacejkaFourWheelModel.hpp"

namespace
{
using VehicleCreator = std::function<std::unique_ptr<VehicleModel>()>;

// 整车模型注册表。后续新增模型时，在这里增加映射即可。
const std::unordered_map<std::string, VehicleCreator> &VehicleRegistry()
{
    static const std::unordered_map<std::string, VehicleCreator> registry = {
        {"PacejkaFourWheelModel", [] { return std::make_unique<PacejkaFourWheelModel>(); }},
    };
    return registry;
}
} // namespace

std::unique_ptr<VehicleModel> RacecarModelFactory::CreateVehicleModel(const std::string &modelType)
{
    const auto &registry = VehicleRegistry();
    const auto found = registry.find(modelType);
    if(found != registry.end())
        return found->second();

    ignwarn << "Unknown vehicle_model type: " << modelType
            << ", falling back to PacejkaFourWheelModel." << std::endl;
    return registry.at("PacejkaFourWheelModel")();
}
