#pragma once

#include <gz/sim/System.hh>
#include <gz/plugin/Register.hh>

#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>

#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>

#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

class WorldCorePlugin : public gz::sim::System,
                    public gz::sim::ISystemConfigure,
                    public gz::sim::ISystemPreUpdate,
                    public gz::sim::ISystemPostUpdate
{
public:
    void Configure(const gz::sim::Entity &entity,    // 挂载此插件的实体
                   const std::shared_ptr<const sdf::Element> &sdf,  // SDF 元素，用于读取参数
                   gz::sim::EntityComponentManager &ecm, // 实体的组件管理器，用于访问和修改实体的组件（如位置、速度等）
                   gz::sim::EventManager &eventMgr) override; // 事件管理器，用于注册和处理事件（如碰撞、传感器触发等）

    void PreUpdate(
        const gz::sim::UpdateInfo &info,
        gz::sim::EntityComponentManager &ecm) override;

    void PostUpdate(
        const gz::sim::UpdateInfo &info,
        const gz::sim::EntityComponentManager &ecm) override;


private:
    // 一阶段粗检：包围球参数（中心为模型局部坐标，半径为米）
    struct BoundingSphereConfig
    {
        gz::math::Vector3d center{0.0, 0.0, 0.0};
        double radius{0.0};
        bool valid{false};
    };

    // 二阶段精检：OBB 参数（size 为长宽高，pose 为相对模型位姿）
    struct ObbConfig
    {
        gz::math::Vector3d size{0.0, 0.0, 0.0};
        gz::math::Pose3d pose{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        bool valid{false};
    };

    // 每类目标（racecar / small_cone / big_cone）的碰撞配置
    struct CollisionAreaConfig
    {
        BoundingSphereConfig sphere;
        ObbConfig obb;
        bool valid{false};
    };

    gz::sim::Entity world_entity{gz::sim::kNullEntity}; // 存储世界实体的ID
    gz::sim::Entity racecar_entity{gz::sim::kNullEntity}; // 存储赛车实体的ID
    std::vector<gz::sim::Entity> cone_entities; // 存储锥桶实体的ID

    std::shared_ptr<sdf::Element> plugin_sdf; // 世界插件 SDF 副本
    CollisionAreaConfig racecar_collision_config; // 赛车碰撞配置
    std::unordered_map<std::string, CollisionAreaConfig> cone_collision_configs; // 各类锥桶配置

    std::vector<std::string> collided_cone_names; // 累计记录：发生过碰撞的锥桶名（去重）
    std::unordered_set<std::string> collided_cone_name_set; // 用于 O(1) 去重

    bool parseCollisionAreaConfig(
        const sdf::ElementPtr &parentElem,
        CollisionAreaConfig &config) const;

    std::string determineConeTypeKey(const gz::sim::components::ModelSdf &modelSdfComp) const;

    bool sphereBroadPhase(
        const gz::math::Pose3d &racecarWorldPose,
        const CollisionAreaConfig &racecarConfig,
        const gz::math::Pose3d &coneWorldPose,
        const CollisionAreaConfig &coneConfig) const;

    bool obbSatNarrowPhase(
        const gz::math::Pose3d &poseA,
        const ObbConfig &obbA,
        const gz::math::Pose3d &poseB,
        const ObbConfig &obbB) const;

    std::string getEntityName(
        const gz::sim::EntityComponentManager &ecm,
        gz::sim::Entity entity) const;

    void findEntities(const gz::sim::EntityComponentManager &ecm); // 查找并存储世界、赛车和锥桶实体的ID

};

// 用于注册插件的宏
IGNITION_ADD_PLUGIN(
    WorldCorePlugin,
    gz::sim::System,
    gz::sim::ISystemConfigure,
    gz::sim::ISystemPreUpdate,
    gz::sim::ISystemPostUpdate
)
