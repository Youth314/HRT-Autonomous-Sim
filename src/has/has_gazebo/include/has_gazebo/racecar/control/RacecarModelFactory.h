#pragma once

#include <memory>
#include <string>

#include "has_gazebo/racecar/control/VehicleModel.hpp"

// 集中管理整车模型的创建逻辑。
// 目的：
// 1. 将“模型名 -> 具体实现”的映射放在单一位置，便于后续扩展；
// 2. 保持 CorePlugin 关注编排，而不是关注具体模型选择细节。
class RacecarModelFactory
{
public:
    static std::unique_ptr<VehicleModel> CreateVehicleModel(const std::string &modelType);
};
