#pragma once

#include <gz/sim/System.hh>
#include <gz/plugin/Register.hh>

#include <gz/sim/Model.hh>
#include <gz/sim/components/Pose.hh>

#include <sdf/Element.hh>

#include <memory>

class ConeCorePlugin : public gz::sim::System,
                       public gz::sim::ISystemConfigure,
                       public gz::sim::ISystemPreUpdate
{
public:
    void Configure(const gz::sim::Entity &entity,    // 挂载此插件的实体
                   const std::shared_ptr<const sdf::Element> &sdf,  // SDF 元素，用于读取参数
                   gz::sim::EntityComponentManager &ecm, // 实体的组件管理器
                   gz::sim::EventManager &eventMgr) override; // 事件管理器

    void PreUpdate(
        const gz::sim::UpdateInfo &info,
        gz::sim::EntityComponentManager &ecm) override;

private:
    gz::sim::Model model;

};

// 用于注册插件的宏
IGNITION_ADD_PLUGIN(
    ConeCorePlugin,
    gz::sim::System,
    gz::sim::ISystemConfigure,
    gz::sim::ISystemPreUpdate
)
