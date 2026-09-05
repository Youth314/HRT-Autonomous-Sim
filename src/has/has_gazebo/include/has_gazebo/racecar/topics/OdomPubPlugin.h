#pragma once

#include <gz/sim/System.hh>
#include <ignition/plugin/Register.hh>

#include <gz/sim/Model.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/math/Pose3.hh>

#include <gz/transport.hh>

#include <memory>
#include <chrono>

class OdomPubPlugin : public gz::sim::System,
                    public gz::sim::ISystemConfigure,
                    public gz::sim::ISystemPostUpdate
{
public:
    ~OdomPubPlugin() override = default;

    void Configure(const gz::sim::Entity &entity,    // 挂载此插件的实体
                   const std::shared_ptr<const sdf::Element> &sdf,  // SDF 元素，用于读取参数
                   gz::sim::EntityComponentManager &ecm, // 实体的组件管理器，用于访问和修改实体的组件（如位置、速度等）
                   gz::sim::EventManager &eventMgr) override; // 事件管理器，用于注册和处理事件（如碰撞、传感器触发等）

    void PostUpdate(
        const gz::sim::UpdateInfo &info,
        const gz::sim::EntityComponentManager &ecm) override;

private:
    gz::sim::Model model_;
    std::shared_ptr<gz::transport::Node> node_;
    gz::transport::Node::Publisher pub_;

    std::chrono::steady_clock::duration lastSimTime{-1}; // 上一次更新的仿真时间
    int pubRateHz{200}; // 发布频率，单位 Hz

    bool hasLastPublishedPose_{false}; // 是否已有上一帧发布位姿
    gz::math::Pose3d lastPublishedPose_; // 上一帧发布位姿（用于差分估速）
    
};

// 用于注册插件的宏
IGNITION_ADD_PLUGIN(
    OdomPubPlugin,
    gz::sim::System,
    gz::sim::ISystemConfigure,
    gz::sim::ISystemPostUpdate
)
