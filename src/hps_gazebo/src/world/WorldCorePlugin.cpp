#include "hps_gazebo/world/WorldCorePlugin.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>

namespace
{
// SAT 计算中的数值稳定项，避免平行轴导致除零/精度问题
constexpr double kSatEpsilon = 1e-6;
}

void WorldCorePlugin::Configure(const gz::sim::Entity &entity,
                               const std::shared_ptr<const sdf::Element> &sdf,
                               gz::sim::EntityComponentManager &ecm,
                               gz::sim::EventManager &eventMgr)
{
    (void)eventMgr;

    this->world_entity = entity;

    if (sdf)
    {
        this->plugin_sdf = sdf->Clone();
    }

    this->racecar_collision_config = {};
    this->cone_collision_configs.clear();

    if (this->plugin_sdf)
    {
        // 从世界插件 SDF 读取 racecar / cone 的碰撞配置
        if (this->plugin_sdf->HasElement("racecar"))
        {
            auto racecarElem = this->plugin_sdf->GetElement("racecar");
            if (!this->parseCollisionAreaConfig(racecarElem, this->racecar_collision_config))
            {
                ignwarn << "WorldCorePlugin: failed to parse <racecar>/<collision_area>." << std::endl;
            }
        }

        if (this->plugin_sdf->HasElement("small_cone"))
        {
            auto smallConeElem = this->plugin_sdf->GetElement("small_cone");
            CollisionAreaConfig config;
            if (this->parseCollisionAreaConfig(smallConeElem, config))
            {
                this->cone_collision_configs["small_cone"] = config;
            }
            else
            {
                ignwarn << "WorldCorePlugin: failed to parse <small_cone>/<collision_area>." << std::endl;
            }
        }

        if (this->plugin_sdf->HasElement("big_cone"))
        {
            auto bigConeElem = this->plugin_sdf->GetElement("big_cone");
            CollisionAreaConfig config;
            if (this->parseCollisionAreaConfig(bigConeElem, config))
            {
                this->cone_collision_configs["big_cone"] = config;
            }
            else
            {
                ignwarn << "WorldCorePlugin: failed to parse <big_cone>/<collision_area>." << std::endl;
            }
        }
    }

    this->collided_cone_names.clear();
    this->collided_cone_name_set.clear();

    ignmsg << "WorldCorePlugin loaded!" << std::endl;

    this->findEntities(ecm);

    
}

void WorldCorePlugin::PreUpdate(
    const gz::sim::UpdateInfo &info,
    gz::sim::EntityComponentManager &ecm)
{
    // 如果还没有找到赛车或锥桶实体，继续尝试查找
    if (this->racecar_entity == gz::sim::kNullEntity || this->cone_entities.empty())
    {
        this->findEntities(ecm);
    }

    if (info.paused)
    {
        return;
    }

    
}

void WorldCorePlugin::PostUpdate(
    const gz::sim::UpdateInfo &info,
    const gz::sim::EntityComponentManager &ecm)
{
    if (info.paused)
    {
        return;
    }

    if (this->racecar_entity == gz::sim::kNullEntity || this->cone_entities.empty())
    {
        return;
    }

    if (!this->racecar_collision_config.valid ||
        !this->racecar_collision_config.sphere.valid ||
        !this->racecar_collision_config.obb.valid)
    {
        return;
    }

    const auto *racecarPoseComp = ecm.Component<gz::sim::components::Pose>(this->racecar_entity);
    if (!racecarPoseComp)
    {
        return;
    }

    const gz::math::Pose3d racecarWorldPose = racecarPoseComp->Data();
    bool collisionListUpdated = false;

    for (const auto coneEntity : this->cone_entities)
    {
        const auto *conePoseComp = ecm.Component<gz::sim::components::Pose>(coneEntity);
        const auto *coneModelSdfComp = ecm.Component<gz::sim::components::ModelSdf>(coneEntity);
        if (!conePoseComp || !coneModelSdfComp)
        {
            continue;
        }

        const std::string coneTypeKey = this->determineConeTypeKey(*coneModelSdfComp);
        auto coneConfigIt = this->cone_collision_configs.find(coneTypeKey);
        if (coneConfigIt == this->cone_collision_configs.end())
        {
            continue;
        }

        const auto &coneConfig = coneConfigIt->second;
        if (!coneConfig.valid || !coneConfig.sphere.valid || !coneConfig.obb.valid)
        {
            continue;
        }

        const gz::math::Pose3d coneWorldPose = conePoseComp->Data();

        // 阶段一：包围球粗检，快速过滤绝大多数不可能碰撞的锥桶
        if (!this->sphereBroadPhase(
                racecarWorldPose,
                this->racecar_collision_config,
                coneWorldPose,
                coneConfig))
        {
            continue;
        }

        // 阶段二：OBB + SAT 精检，确认真实碰撞
        if (!this->obbSatNarrowPhase(
                racecarWorldPose,
                this->racecar_collision_config.obb,
                coneWorldPose,
                coneConfig.obb))
        {
            continue;
        }

        const std::string coneName = this->getEntityName(ecm, coneEntity);
        // 累计记录：同名锥桶只记录一次
        if (this->collided_cone_name_set.insert(coneName).second)
        {
            this->collided_cone_names.push_back(coneName);
            collisionListUpdated = true;
        }
    }

    if (collisionListUpdated)
    {
        ignmsg << "WorldCorePlugin collided cones [" << this->collided_cone_names.size() << "]: ";
        for (size_t i = 0; i < this->collided_cone_names.size(); ++i)
        {
            ignmsg << this->collided_cone_names[i];
            if (i + 1 < this->collided_cone_names.size())
            {
                ignmsg << ", ";
            }
        }
        ignmsg << std::endl;
    }


}

void WorldCorePlugin::findEntities(const gz::sim::EntityComponentManager &ecm)
{
    this->racecar_entity = gz::sim::kNullEntity;
    this->cone_entities.clear();

    ecm.Each<gz::sim::components::Model, gz::sim::components::ModelSdf>(
        [this](const gz::sim::Entity &entity,
               const gz::sim::components::Model *,
               const gz::sim::components::ModelSdf *modelSdfComp) -> bool
        {
            const auto &modelSdf = modelSdfComp->Data();
            if (!modelSdf.Element() || !modelSdf.Element()->HasElement("type"))
            {
                return true;
            }

            const std::string type = modelSdf.Element()->Get<std::string>("type");
            if (type == "racecar")
            {
                this->racecar_entity = entity;
            }
            else if (type == "cone")
            {
                this->cone_entities.push_back(entity);
            }

            return true;
        });

}

bool WorldCorePlugin::parseCollisionAreaConfig(
    const sdf::ElementPtr &parentElem,
    CollisionAreaConfig &config) const
{
    if (!parentElem || !parentElem->HasElement("collision_area"))
    {
        return false;
    }

    auto collisionAreaElem = parentElem->GetElement("collision_area");

    CollisionAreaConfig parsedConfig;

    if (collisionAreaElem->HasElement("bounding_sphere"))
    {
        auto sphereElem = collisionAreaElem->GetElement("bounding_sphere");
        parsedConfig.sphere.center =
            sphereElem->Get<gz::math::Vector3d>("center", parsedConfig.sphere.center).first;
        parsedConfig.sphere.radius =
            sphereElem->Get<double>("radius", parsedConfig.sphere.radius).first;
        parsedConfig.sphere.valid = parsedConfig.sphere.radius > 0.0;
    }

    if (collisionAreaElem->HasElement("obb"))
    {
        auto obbElem = collisionAreaElem->GetElement("obb");
        parsedConfig.obb.size =
            obbElem->Get<gz::math::Vector3d>("size", parsedConfig.obb.size).first;
        parsedConfig.obb.pose =
            obbElem->Get<gz::math::Pose3d>("pose", parsedConfig.obb.pose).first;

        const auto &size = parsedConfig.obb.size;
        parsedConfig.obb.valid = size.X() > 0.0 && size.Y() > 0.0 && size.Z() > 0.0;
    }

    parsedConfig.valid = parsedConfig.sphere.valid && parsedConfig.obb.valid;
    if (!parsedConfig.valid)
    {
        return false;
    }

    config = parsedConfig;
    return true;
}

std::string WorldCorePlugin::determineConeTypeKey(
    const gz::sim::components::ModelSdf &modelSdfComp) const
{
    // 当前通过模型名区分大小锥桶：含 "big" -> big_cone，否则 small_cone
    const std::string modelName = modelSdfComp.Data().Name();

    std::string lowerModelName = modelName;
    std::transform(lowerModelName.begin(), lowerModelName.end(), lowerModelName.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

    if (lowerModelName.find("big") != std::string::npos)
    {
        return "big_cone";
    }

    return "small_cone";
}

bool WorldCorePlugin::sphereBroadPhase(
    const gz::math::Pose3d &racecarWorldPose,
    const CollisionAreaConfig &racecarConfig,
    const gz::math::Pose3d &coneWorldPose,
    const CollisionAreaConfig &coneConfig) const
{
    // 注意：center 是局部坐标，需要通过当前姿态旋转并平移到世界系
    const gz::math::Vector3d racecarCenter =
        racecarWorldPose.Pos() + racecarWorldPose.Rot().RotateVector(racecarConfig.sphere.center);
    const gz::math::Vector3d coneCenter =
        coneWorldPose.Pos() + coneWorldPose.Rot().RotateVector(coneConfig.sphere.center);

    const double radiiSum = racecarConfig.sphere.radius + coneConfig.sphere.radius;
    return racecarCenter.Distance(coneCenter) <= radiiSum;
}

bool WorldCorePlugin::obbSatNarrowPhase(
    const gz::math::Pose3d &poseA,
    const ObbConfig &obbA,
    const gz::math::Pose3d &poseB,
    const ObbConfig &obbB) const
{
    // obb.pose 是相对模型位姿，这里转换为世界系 OBB 位姿
    const gz::math::Pose3d worldObbPoseA = poseA * obbA.pose;
    const gz::math::Pose3d worldObbPoseB = poseB * obbB.pose;

    const std::array<gz::math::Vector3d, 3> axisA{
        worldObbPoseA.Rot().RotateVector(gz::math::Vector3d::UnitX),
        worldObbPoseA.Rot().RotateVector(gz::math::Vector3d::UnitY),
        worldObbPoseA.Rot().RotateVector(gz::math::Vector3d::UnitZ)};

    const std::array<gz::math::Vector3d, 3> axisB{
        worldObbPoseB.Rot().RotateVector(gz::math::Vector3d::UnitX),
        worldObbPoseB.Rot().RotateVector(gz::math::Vector3d::UnitY),
        worldObbPoseB.Rot().RotateVector(gz::math::Vector3d::UnitZ)};

    const std::array<double, 3> halfA{
        obbA.size.X() * 0.5,
        obbA.size.Y() * 0.5,
        obbA.size.Z() * 0.5};

    const std::array<double, 3> halfB{
        obbB.size.X() * 0.5,
        obbB.size.Y() * 0.5,
        obbB.size.Z() * 0.5};

    std::array<std::array<double, 3>, 3> rotation{};
    std::array<std::array<double, 3>, 3> absRotation{};

    // SAT 轴 1~3：A 的三个主轴
    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            rotation[i][j] = axisA[i].Dot(axisB[j]);
            absRotation[i][j] = std::abs(rotation[i][j]) + kSatEpsilon;
        }
    }

    const gz::math::Vector3d translationWorld = worldObbPoseB.Pos() - worldObbPoseA.Pos();
    const std::array<double, 3> translation{
        translationWorld.Dot(axisA[0]),
        translationWorld.Dot(axisA[1]),
        translationWorld.Dot(axisA[2])};

    for (int i = 0; i < 3; ++i)
    {
        const double ra = halfA[i];
        const double rb =
            halfB[0] * absRotation[i][0] +
            halfB[1] * absRotation[i][1] +
            halfB[2] * absRotation[i][2];

        if (std::abs(translation[i]) > ra + rb)
        {
            return false;
        }
    }

    // SAT 轴 4~6：B 的三个主轴
    for (int j = 0; j < 3; ++j)
    {
        const double ra =
            halfA[0] * absRotation[0][j] +
            halfA[1] * absRotation[1][j] +
            halfA[2] * absRotation[2][j];
        const double rb = halfB[j];

        const double projection =
            std::abs(translation[0] * rotation[0][j] +
                     translation[1] * rotation[1][j] +
                     translation[2] * rotation[2][j]);

        if (projection > ra + rb)
        {
            return false;
        }
    }

    // SAT 轴 7~15：A_i × B_j 的九个叉乘轴
    for (int i = 0; i < 3; ++i)
    {
        const int i1 = (i + 1) % 3;
        const int i2 = (i + 2) % 3;

        for (int j = 0; j < 3; ++j)
        {
            const int j1 = (j + 1) % 3;
            const int j2 = (j + 2) % 3;

            const double ra =
                halfA[i1] * absRotation[i2][j] +
                halfA[i2] * absRotation[i1][j];
            const double rb =
                halfB[j1] * absRotation[i][j2] +
                halfB[j2] * absRotation[i][j1];

            const double projection =
                std::abs(translation[i2] * rotation[i1][j] -
                         translation[i1] * rotation[i2][j]);

            if (projection > ra + rb)
            {
                return false;
            }
        }
    }

    return true;
}

std::string WorldCorePlugin::getEntityName(
    const gz::sim::EntityComponentManager &ecm,
    gz::sim::Entity entity) const
{
    const auto *nameComp = ecm.Component<gz::sim::components::Name>(entity);
    if (nameComp)
    {
        return nameComp->Data();
    }

    return std::to_string(entity);
}
