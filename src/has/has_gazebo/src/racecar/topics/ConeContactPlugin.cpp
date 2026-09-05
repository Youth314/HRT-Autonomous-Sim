#include "has_gazebo/racecar/topics/ConeContactPlugin.h"

#include <has_core/common/TrackProvider.hpp>

#include "has_gazebo/gz_log.hpp"
#include <gz/sim/Util.hh>
#include <gz/sim/components/AngularVelocityCmd.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/LinearVelocityCmd.hh>
#include <gz/sim/components/Link.hh>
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

    // 从 TrackProvider 获取蓝图锥桶名单（类型的权威来源，不依赖命名约定）。
    // fail-fast：加载失败则名单为空，检测停用并在日志中醒目报错。
    {
        has::common::TrackProvider track_provider;
        const auto [ok, error] = track_provider.Load();
        if (!ok)
        {
            ignerr << "ConeContactPlugin: failed to load track data, "
                   << "cone collision detection is DISABLED: " << error << std::endl;
        }
        else
        {
            const auto names = track_provider.GetConeNames();
            this->coneNames_.insert(names.begin(), names.end());
        }
    }

    this->node_ = std::make_shared<gz::transport::Node>();

    // 发布锥桶碰撞事件（内容为锥桶模型名，每个锥桶仅发布一次）
    this->cone_collision_pub_ = this->node_->Advertise<gz::msgs::StringMsg>("/sim/cone_collision");

    // 订阅 contact sensor 的接触数据
    this->node_->Subscribe(this->contactTopic, &ConeContactPlugin::OnContactsMsg, this);

    // 订阅车辆事件：INITIALIZED 表示车辆已复位到起点（含首次启动与 RESET 后），
    // 以其作为"新一轮开始"的重置信号。
    // 注意不能使用 /core/set_pose：它是通用位姿指令，PlanningSimulatorNode
    // 回放模式下会被高频连续发布，不具备"重置"语义。
    this->node_->Subscribe("/sim/racecar_event", &ConeContactPlugin::OnRacecarEventMsg, this);
}

void ConeContactPlugin::PreUpdate(const gz::sim::UpdateInfo &info,
                                  gz::sim::EntityComponentManager &ecm)
{
    (void) info;

    // 首个仿真步做实体绑定（此时世界中的锥桶均已加载完成）
    if (!this->coneEntitiesBound_) {
        BindConeEntities(ecm);
        this->coneEntitiesBound_ = true;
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

void ConeContactPlugin::BindConeEntities(gz::sim::EntityComponentManager &ecm)
{
    std::lock_guard<std::mutex> lock(this->mutex_);

    ecm.Each<gz::sim::components::Model,
             gz::sim::components::Name,
             gz::sim::components::Pose>(
        [&](const gz::sim::Entity &model_entity,
            const gz::sim::components::Model *,
            const gz::sim::components::Name *name,
            const gz::sim::components::Pose *pose) -> bool
        {
            if (this->coneNames_.count(name->Data()) == 0) {
                return true; // 不在蓝图名单中，非锥桶
            }

            this->coneInitialPoses_[model_entity] = pose->Data();

            // 该模型下所有 link 的所有 collision 实体 -> 锥桶名，
            // 供接触消息按实体 ID 直接判定（此后不再解析字符串）
            for (const auto &link_entity :
                 ecm.ChildrenByComponents(model_entity, gz::sim::components::Link())) {
                for (const auto &collision_entity :
                     ecm.ChildrenByComponents(link_entity, gz::sim::components::Collision())) {
                    this->collisionToCone_[collision_entity] = name->Data();
                }
            }
            return true;
        });

    // 绑定数不足 = 蓝图与 world 不一致（如忘记 has build），启动即暴露
    if (this->coneInitialPoses_.size() != this->coneNames_.size()) {
        ignwarn << "ConeContactPlugin: bound " << this->coneInitialPoses_.size()
                << " of " << this->coneNames_.size()
                << " cones from track blueprint; world and track json may be out of sync."
                << std::endl;
    }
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
    // 流程：遍历所有接触对 -> 按碰撞实体 ID 查绑定表 -> 去重 -> 首次碰撞发布事件
    for (int i = 0; i < msg.contact_size(); ++i) {
        const auto &contact = msg.contact(i);

        // 接触双方都检查（锥桶可能在任意一侧）
        for (const uint64_t collision_id : {contact.collision1().id(), contact.collision2().id()}) {
            std::string cone_name;
            {
                std::lock_guard<std::mutex> lock(this->mutex_);
                const auto it = this->collisionToCone_.find(collision_id);
                if (it == this->collisionToCone_.end()) {
                    continue; // 非锥桶碰撞体
                }
                if (!this->hitCones_.insert(it->second).second) {
                    continue; // 该锥桶已统计过
                }
                cone_name = it->second;
            }

            gz::msgs::StringMsg eventMsg;
            eventMsg.set_data(cone_name);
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
