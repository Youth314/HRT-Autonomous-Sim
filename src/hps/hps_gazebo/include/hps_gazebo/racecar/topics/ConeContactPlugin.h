#pragma once

#include <gz/sim/System.hh>
#include <gz/plugin/Register.hh>

#include <gz/sim/Model.hh>
#include <gz/transport.hh>

#include <ignition/msgs/contacts.pb.h>
#include <ignition/msgs/pose.pb.h>

#include <memory>
#include <mutex>
#include <set>
#include <string>

class ConeContactPlugin : public gz::sim::System,
                          public gz::sim::ISystemConfigure
{
public:
    ~ConeContactPlugin() override = default;

    void Configure(const gz::sim::Entity &entity,    // 挂载此插件的实体
                   const std::shared_ptr<const sdf::Element> &sdf,  // SDF 元素，用于读取参数
                   gz::sim::EntityComponentManager &ecm, // 实体的组件管理器
                   gz::sim::EventManager &eventMgr) override; // 事件管理器

private:
    // contact sensor 消息回调：筛选锥桶接触，去重后发布碰撞事件
    void OnContactsMsg(const gz::msgs::Contacts &msg);

    // 车辆重置（set_pose 传送）回调：清零已碰撞锥桶统计
    void OnSetPoseMsg(const gz::msgs::Pose &msg);

    std::shared_ptr<gz::transport::Node> node_;
    gz::transport::Node::Publisher cone_collision_pub_;

    gz::sim::Model model_;

    // contact sensor 的 Gazebo 话题。Fortress 的 Contact 系统会忽略 <sensor><topic>，
    // 实际发布在 scoped 默认路径上，因此默认在 Configure 中按实体名自动拼接，
    // SDF 参数 <contact_topic> 仅作为手动覆盖入口。
    std::string contactTopic;
    std::string coneNamePrefix{"cone_"};               // 锥桶模型名前缀，用于筛选接触对象

    std::mutex mutex_;               // 保护 hitCones_（transport 回调可能并发触发）
    std::set<std::string> hitCones_; // 已统计过碰撞的锥桶模型名集合
};

// 用于注册插件的宏
IGNITION_ADD_PLUGIN(
    ConeContactPlugin,
    gz::sim::System,
    gz::sim::ISystemConfigure
)
