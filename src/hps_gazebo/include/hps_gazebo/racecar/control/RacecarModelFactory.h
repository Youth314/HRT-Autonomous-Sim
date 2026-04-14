#pragma once

#include <memory>
#include <string>

#include "hps_gazebo/racecar/control/dynamics/DynamicsModel.hpp"
#include "hps_gazebo/racecar/control/executors/ExecutorModel.hpp"
#include "hps_gazebo/racecar/control/tires/TireModel.hpp"

// 集中管理 racecar 控制链中各类模型的创建逻辑。
// 目的：
// 1. 避免在 CorePlugin 中散落重复的 if/else 类型分发；
// 2. 将“模型名 -> 具体实现”的映射放在单一位置，便于后续扩展；
// 3. 保持 CorePlugin 关注编排，而不是关注具体模型选择细节。
class RacecarModelFactory
{
public:
    static std::unique_ptr<ExecutorModel> CreateExecutorModel(const std::string &modelType);
    static std::unique_ptr<TireModel> CreateTireModel(const std::string &modelType);
    static std::unique_ptr<DynamicsModel> CreateDynamicsModel(const std::string &modelType);
};

