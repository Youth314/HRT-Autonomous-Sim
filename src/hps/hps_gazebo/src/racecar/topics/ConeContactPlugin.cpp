#include "hps_gazebo/racecar/topics/ConeContactPlugin.h"

#include <gz/sim/Util.hh>
#include <gz/sim/components/AngularVelocityCmd.hh>
#include <gz/sim/components/LinearVelocityCmd.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/PoseCmd.hh>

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

    // 订阅车辆事件：INITIALIZED 表示车辆已复位到起点（含首次启动与 RESET 后），
    // 以其作为"新一轮开始"的重置信号。
    // 注意不能使用 /core/set_pose：它是通用位姿指令，FinalWaypointsSubNode
    // 回放模式下会被高频连续发布，不具备"重置"语义。
    this->node_->Subscribe("/sim/racecar_event", &ConeContactPlugin::OnRacecarEventMsg, this);
}

void ConeContactPlugin::PreUpdate(const gz::sim::UpdateInfo &info,
                                  gz::sim::EntityComponentManager &ecm)
{
    (void) info;

    // 首个仿真步记录锥桶初始位姿（此时世界中的锥桶均已加载完成）
    if (!this->conePosesCaptured_) {
        CaptureConeInitialPoses(ecm);
        this->conePosesCaptured_ = true;
        return;
    }

    // 上一步复位时下发的一次性速度清零命令，在本步移除，避免锥桶速度被永久钉死
    if (this->velocityCmdCleanupPending_) {
        for (const auto &[cone_entity, pose] : this->coneInitialPoses_) {
            (void) pose;
            const gz::sim::Model cone_model(cone_entity);
            const auto link_entity = cone_model.CanonicalLink(ecm);
            if (link_entity != gz::sim::kNullEntity) {
                ecm.RemoveComponent<gz::sim::components::LinearVelocityCmd>(link_entity);
                ecm.RemoveComponent<gz::sim::components::AngularVelocityCmd>(link_entity);
            }
        }
        this->velocityCmdCleanupPending_ = false;
    }

    // 消费重置请求（exchange 保证仅执行一次）
    if (this->resetRequested_.exchange(false)) {
        ResetCones(ecm);
    }
}

void ConeContactPlugin::CaptureConeInitialPoses(gz::sim::EntityComponentManager &ecm)
{
    ecm.Each<gz::sim::components::Model,
             gz::sim::components::Name,
             gz::sim::components::Pose>(
        [&](const gz::sim::Entity &model_entity,
            const gz::sim::components::Model *,
            const gz::sim::components::Name *name,
            const gz::sim::components::Pose *pose) -> bool
        {
            if (name->Data().rfind(this->coneNamePrefix, 0) == 0) {
                this->coneInitialPoses_[model_entity] = pose->Data();
            }
            return true;
        });
}

void ConeContactPlugin::ResetCones(gz::sim::EntityComponentManager &ecm)
{
    using gz::sim::components::WorldPoseCmd;
    using gz::sim::ComponentState;

    // 清零碰撞统计
    {
        std::lock_guard<std::mutex> lock(this->mutex_);
        this->hitCones_.clear();
    }

    // 将所有锥桶复位到初始位姿，并通过一次性速度命令清零残余速度（防止漂移延续）
    const gz::math::Vector3d zero_vec(0.0, 0.0, 0.0);
    for (const auto &[cone_entity, initial_pose] : this->coneInitialPoses_) {
        if (auto *cmd = ecm.Component<WorldPoseCmd>(cone_entity)) {
            cmd->Data() = initial_pose;
        } else {
            ecm.CreateComponent(cone_entity, WorldPoseCmd(initial_pose));
        }
        ecm.SetChanged(cone_entity, WorldPoseCmd::typeId, ComponentState::OneTimeChange);

        const gz::sim::Model cone_model(cone_entity);
        const auto link_entity = cone_model.CanonicalLink(ecm);
        if (link_entity != gz::sim::kNullEntity) {
            ecm.CreateComponent(link_entity, gz::sim::components::LinearVelocityCmd(zero_vec));
            ecm.CreateComponent(link_entity, gz::sim::components::AngularVelocityCmd(zero_vec));
        }
    }
    this->velocityCmdCleanupPending_ = true;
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

void ConeContactPlugin::OnRacecarEventMsg(const gz::msgs::StringMsg &msg)
{
    // INITIALIZED 在车辆回到起点后发布（首次启动与每次 RESET 后各一次）
    if (msg.data() == "INITIALIZED") {
        this->resetRequested_ = true;
    }
}
