#include "hps_gazebo/cone/ConeCorePlugin.h"

#include <yaml-cpp/yaml.h>
#include <cstdlib>
#include <filesystem>

void ConeCorePlugin::Configure(const gz::sim::Entity &entity,
                               const std::shared_ptr<const sdf::Element> &sdf,
                               gz::sim::EntityComponentManager &ecm,
                               gz::sim::EventManager &eventMgr)
{
    ignmsg << "ConeCorePlugin loaded!" << std::endl;

    // 基础设置
    this->model = gz::sim::Model(entity);

}

void ConeCorePlugin::PreUpdate(
    const gz::sim::UpdateInfo &info,
    gz::sim::EntityComponentManager &ecm)
{
    if(!this->model.Valid(ecm))
        return;

    
}

