#pragma once

#include <gz/sim/System.hh>
#include <gz/plugin/Register.hh>

#include <gz/sim/Model.hh>
#include <gz/math/Pose3.hh>
#include <gz/transport.hh>

#include <ignition/msgs/contacts.pb.h>
#include <ignition/msgs/stringmsg.pb.h>

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <unordered_map>

class ConeContactPlugin : public gz::sim::System,
                          public gz::sim::ISystemConfigure,
                          public gz::sim::ISystemPreUpdate
{
public:
    ~ConeContactPlugin() override = default;

    void Configure(const gz::sim::Entity &entity,    // 挂载此插件的实体
                   const std::shared_ptr<const sdf::Element> &sdf,  // SDF 元素，用于读取参数
                   gz::sim::EntityComponentManager &ecm, // 实体的组件管理器
                   gz::sim::EventManager &eventMgr) override; // 事件管理器

    void PreUpdate(const gz::sim::UpdateInfo &info,
                   gz::sim::EntityComponentManager &ecm) override;

private:
    // contact sensor 消息回调：按碰撞实体 ID 判定锥桶，去重后发布碰撞事件
    void OnContactsMsg(const gz::msgs::Contacts &msg);

    // 车辆事件回调：收到 INITIALIZED（车辆已回到起点）时请求重置
    void OnRacecarEventMsg(const gz::msgs::StringMsg &msg);

    // 首个仿真步做实体绑定：按 TrackProvider 名单解析锥桶实体，
    // 记录初始位姿并建立"碰撞实体 ID -> 锥桶名"映射（此后判定不再依赖名字）
    void BindConeEntities(gz::sim::EntityComponentManager &ecm);

    // 清零碰撞统计，并将所有锥桶复位到初始位姿（速度清零）
    void ResetCones(gz::sim::EntityComponentManager &ecm);

    std::shared_ptr<gz::transport::Node> node_;
    gz::transport::Node::Publisher cone_collision_pub_;

    gz::sim::Model model_;

    // contact sensor 的 Gazebo 话题。Fortress 的 Contact 系统会忽略 <sensor><topic>，
    // 实际发布在 scoped 默认路径上，因此默认在 Configure 中按实体名自动拼接，
    // SDF 参数 <contact_topic> 仅作为手动覆盖入口。
    std::string contactTopic;

    // 蓝图锥桶名单（来自 TrackProvider，类型的权威来源；加载失败时为空 = 检测停用）
    std::set<std::string> coneNames_;

    std::mutex mutex_; // 保护 hitCones_ 与 collisionToCone_（transport 回调可能并发触发）
    std::set<std::string> hitCones_;                          // 已统计过碰撞的锥桶名集合
    std::unordered_map<uint64_t, std::string> collisionToCone_; // 碰撞实体 ID -> 锥桶名

    // 重置管理：回调线程仅置标志位，副作用统一由 PreUpdate（仿真主线程）执行
    std::atomic<bool> resetRequested_{false};
    bool coneEntitiesBound_{false};
    bool velocityCmdCleanupPending_{false}; // 复位下一步移除一次性的速度清零命令
    std::unordered_map<gz::sim::Entity, gz::math::Pose3d> coneInitialPoses_; // 锥桶实体 -> 初始位姿
};

// 用于注册插件的宏
IGNITION_ADD_PLUGIN(
    ConeContactPlugin,
    gz::sim::System,
    gz::sim::ISystemConfigure,
    gz::sim::ISystemPreUpdate
)
