#include "hps_gazebo/racecar/topics/ConeContactPlugin.h"

#include <gz/sim/Util.hh>
#include <gz/sim/components/Name.hh>

#include <ignition/msgs/stringmsg.pb.h>

void ConeContactPlugin::Configure(const gz::sim::Entity &entity,
                                  const std::shared_ptr<const sdf::Element> &sdf,
                                  gz::sim::EntityComponentManager &ecm,
                                  gz::sim::EventManager &eventMgr)
{
    // 避免未使用参数的编译警告
    (void) eventMgr;

    this->model_ = gz::sim::Model(entity);

    if (sdf && sdf->HasElement("contact_topic")) {
        this->contactTopic = sdf->Get<std::string>("contact_topic");
    } else {
        // 按实体名拼接 contact sensor 的 scoped 默认话题
        // （link 名 chassis 与 sensor 名 cone_contact_sensor 与 racecar.sdf.xacro 保持一致）
        const auto world_entity = gz::sim::worldEntity(ecm);
        const std::string world_name = ecm.Component<gz::sim::components::Name>(world_entity)->Data();
        this->contactTopic = "/world/" + world_name + "/model/" + this->model_.Name(ecm) +
                             "/link/chassis/sensor/cone_contact_sensor/contact";
    }
    if (sdf && sdf->HasElement("cone_name_prefix")) {
        this->coneNamePrefix = sdf->Get<std::string>("cone_name_prefix");
    }

    this->node_ = std::make_shared<gz::transport::Node>();

    // 发布锥桶碰撞事件（内容为锥桶模型名，每个锥桶仅发布一次）
    this->cone_collision_pub_ = this->node_->Advertise<gz::msgs::StringMsg>("/sim/cone_collision");

    // 订阅 contact sensor 的接触数据
    this->node_->Subscribe(this->contactTopic, &ConeContactPlugin::OnContactsMsg, this);

    // 订阅位姿命令：车辆被重置时清零统计
    this->node_->Subscribe("/core/set_pose", &ConeContactPlugin::OnSetPoseMsg, this);
}

void ConeContactPlugin::OnContactsMsg(const gz::msgs::Contacts &msg)
{
    // 流程：遍历所有接触对 -> 从实体名中取出模型名 -> 前缀筛选锥桶 -> 去重 -> 首次碰撞发布事件
    for (int i = 0; i < msg.contact_size(); ++i) {
        const auto &contact = msg.contact(i);

        // 接触双方实体名格式为 "模型名::链接名::碰撞体名"，两侧都检查（锥桶可能在任意一侧）
        for (const std::string &scopedName : {contact.collision1().name(), contact.collision2().name()}) {
            const std::string modelName = scopedName.substr(0, scopedName.find("::"));
            if (modelName.rfind(this->coneNamePrefix, 0) != 0) {
                continue; // 非锥桶模型
            }

            {
                std::lock_guard<std::mutex> lock(this->mutex_);
                if (!this->hitCones_.insert(modelName).second) {
                    continue; // 该锥桶已统计过
                }
            }

            gz::msgs::StringMsg eventMsg;
            eventMsg.set_data(modelName);
            this->cone_collision_pub_.Publish(eventMsg);
        }
    }
}

void ConeContactPlugin::OnSetPoseMsg(const gz::msgs::Pose &msg)
{
    (void) msg;

    // 车辆被传送（重置）时清空已碰撞集合，重新开始统计
    std::lock_guard<std::mutex> lock(this->mutex_);
    this->hitCones_.clear();
}
