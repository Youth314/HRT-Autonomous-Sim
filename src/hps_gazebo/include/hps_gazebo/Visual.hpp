#pragma once

#include <gz/sim/Entity.hh>
#include <string>
#include <unordered_map>
#include <utility>

#include <sdf/Box.hh>
#include <sdf/Geometry.hh>
#include <sdf/Link.hh>
#include <sdf/Material.hh>
#include <sdf/Sphere.hh>
#include <sdf/Visual.hh>

#include <gz/math/Color.hh>
#include <gz/math/Pose3.hh>

#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/SdfEntityCreator.hh>

struct VisualColor
{
	double r = 1.0;
	double g = 1.0;
	double b = 1.0;
	double a = 0.3;

	gz::math::Color ToGzColor() const
	{
		return gz::math::Color(this->r, this->g, this->b, this->a);
	}
};

struct SphereVisualDesc
{
	gz::math::Pose3d pose = gz::math::Pose3d::Zero;
	double radius = 1.0;
	VisualColor color{1.0, 0.0, 0.0, 0.3};
};

struct BoxVisualDesc
{
	gz::math::Pose3d pose = gz::math::Pose3d::Zero;
	gz::math::Vector3d size = gz::math::Vector3d(1.0, 1.0, 1.0);
	VisualColor color{0.0, 0.0, 1.0, 0.3};
};

enum class VisualKind
{
	Sphere,
	Box
};

struct VisualDesc
{
	VisualKind kind{VisualKind::Sphere};
	SphereVisualDesc sphere{};
	BoxVisualDesc box{};
};

class VisualManager
{
public:
	VisualManager() = default;

	VisualManager(gz::sim::EntityComponentManager &ecm,
				  gz::sim::EventManager &eventMgr,
				  const gz::sim::Entity &parentEntity,
				  const std::string &containerName = "visual_container_runtime")
	{
		this->Initialize(ecm, eventMgr, parentEntity, containerName);
	}

	bool Initialize(gz::sim::EntityComponentManager &ecm,
					gz::sim::EventManager &eventMgr,
					const gz::sim::Entity &parentEntity,
					const std::string &containerName = "visual_container_runtime")
	{
		this->eventManager = &eventMgr;

        // 创建容器实体
		if(!containerName.empty())
		{
			this->containerName = containerName;
		}
		if(this->containerEntity != gz::sim::kNullEntity)
		{
			return true;
		}

		return this->CreateContainer(ecm, parentEntity);
	}

	void SetEventManager(gz::sim::EventManager *eventMgr)
	{
		this->eventManager = eventMgr;
	}

    // 注册视觉配置（覆盖同名配置）
	void Register(const std::string &name, const VisualDesc &desc)
	{
        this->visualDescs[name] = desc;
    }

    void Register(const std::string &name, const SphereVisualDesc &desc)
    {
        VisualDesc visualDesc;
        visualDesc.kind = VisualKind::Sphere;
        visualDesc.sphere = desc;
        this->Register(name, visualDesc);
    }

    void Register(const std::string &name, const BoxVisualDesc &desc)
    {
        VisualDesc visualDesc;
        visualDesc.kind = VisualKind::Box;
        visualDesc.box = desc;
        this->Register(name, visualDesc);
    }

    // 注销视觉配置
	void Unregister(const std::string &name, gz::sim::EntityComponentManager &ecm)
    {
        if(!this->IsRegistered(name))
        {
            return;
        }

        // 删除对应实体
        this->RemoveVisualEntity(ecm, name);
        // 从注册表中删除
        this->visualDescs.erase(name);
	}

    // 注销所有视觉配置（同时删除所有实体）
	void UnregisterAll(gz::sim::EntityComponentManager &ecm)
	{
        // 逐个删除实体
        for(const auto &pair : this->visualDescs)
        {
            this->RemoveVisualEntity(ecm, pair.first);
        }

        // 清空注册表
        this->visualDescs.clear();
	}

	void SetVisibilityByName(gz::sim::EntityComponentManager &ecm,
						 const std::string &name,
						 bool visible)
	{
		if(!this->IsRegistered(name))
        { // 没有注册过的视觉配置则直接返回
            return;
        }

        if(visible && this->IsVisible(name))
        { // 已经可见则直接返回
            return;
        }

        if(!visible && !this->IsVisible(name))
        { // 已经不可见则直接返回
            return;
        }

        // 隐藏视觉
        if(!visible)
        {
            // 直接删除实体
            RemoveVisualEntity(ecm, name);
        }

        // 显示视觉
        if(visible)
        {
            // 创建实体
            if(visualDescs[name].kind == VisualKind::Sphere)
            {
                CreateVisualEntity(ecm, name, visualDescs[name].sphere);
            }
            else if(visualDescs[name].kind == VisualKind::Box)
            {
                CreateVisualEntity(ecm, name, visualDescs[name].box);
            }
        }


	}


private:
    gz::sim::EventManager *eventManager{nullptr};
    gz::sim::Entity containerEntity{gz::sim::kNullEntity};
	std::string containerName{"visual_container_runtime"};
    
    // 配置列表
    std::unordered_map<std::string, VisualDesc> visualDescs;
    bool IsRegistered(const std::string &name) const
    {
        return this->visualDescs.find(name) != this->visualDescs.end();
    }
    
    // 实体列表
    std::unordered_map<std::string, gz::sim::Entity> visualEntities;
    bool IsVisible(const std::string &name) const
    {
        return this->visualEntities.find(name) != visualEntities.end();
    }

	void CreateVisualEntity(gz::sim::EntityComponentManager &ecm,
						const std::string &name,
						const SphereVisualDesc &desc)
	{
        // 创建球体视觉
		sdf::Sphere sphereShape;
		sphereShape.SetRadius(desc.radius);

		sdf::Geometry sphereGeom;
		sphereGeom.SetType(sdf::GeometryType::SPHERE);
		sphereGeom.SetSphereShape(sphereShape);

		sdf::Material sphereMat;
		sphereMat.SetAmbient(desc.color.ToGzColor());
		sphereMat.SetDiffuse(desc.color.ToGzColor());

		sdf::Visual sphereVisual;
		sphereVisual.SetName(name);
		sphereVisual.SetGeom(sphereGeom);
		sphereVisual.SetMaterial(sphereMat);
		sphereVisual.SetRawPose(desc.pose);

        // 创建实体并设置父子关系
        gz::sim::SdfEntityCreator creator(ecm, *this->eventManager);
		const auto visualEntity = creator.CreateEntities(&sphereVisual);
		if(visualEntity == gz::sim::kNullEntity)
		{
			return;
		}
		creator.SetParent(visualEntity, this->containerEntity);

        // 存储实体
		this->visualEntities[name] = visualEntity;
	}

	void CreateVisualEntity(gz::sim::EntityComponentManager &ecm,
						const std::string &name,
						const BoxVisualDesc &desc)
	{
		sdf::Box boxShape;
		boxShape.SetSize(desc.size);

		sdf::Geometry boxGeom;
		boxGeom.SetType(sdf::GeometryType::BOX);
		boxGeom.SetBoxShape(boxShape);

		sdf::Material boxMat;
		boxMat.SetAmbient(desc.color.ToGzColor());
		boxMat.SetDiffuse(desc.color.ToGzColor());

		sdf::Visual boxVisual;
		boxVisual.SetName(name);
		boxVisual.SetGeom(boxGeom);
		boxVisual.SetMaterial(boxMat);
		boxVisual.SetRawPose(desc.pose);

        // 创建实体并设置父子关系
        gz::sim::SdfEntityCreator creator(ecm, *this->eventManager);
        const auto visualEntity = creator.CreateEntities(&boxVisual);
        if(visualEntity == gz::sim::kNullEntity)
        {
            return;
        }
        creator.SetParent(visualEntity, this->containerEntity);

        // 存储实体
        this->visualEntities[name] = visualEntity;
	}

    void RemoveVisualEntity(gz::sim::EntityComponentManager &ecm, const std::string &name)
    {
        if (visualEntities.find(name) == visualEntities.end())
        {
            return;
        }

        ecm.RequestRemoveEntity(visualEntities[name]);

        visualEntities.erase(name);
    }

	bool CreateContainer(gz::sim::EntityComponentManager &ecm,
					 const gz::sim::Entity &parentEntity)
	{
		if(this->containerEntity != gz::sim::kNullEntity)
		{
			return true;
		}

		sdf::Link containerLink;
		containerLink.SetName(this->containerName);
		containerLink.SetRawPose(gz::math::Pose3d::Zero);

		gz::sim::SdfEntityCreator creator(ecm, *this->eventManager);
		this->containerEntity = creator.CreateEntities(&containerLink);
		if(this->containerEntity == gz::sim::kNullEntity)
		{
			return false;
		}

		creator.SetParent(this->containerEntity, parentEntity);
		return true;
	}


	

};

/*
使用方法：
在初始化函数（Configure）里先 Initialize(...) 创建容器实体。
创建并注册：调用 Create(...).
隐藏：调用 SetVisibilityByName(..., false)。
恢复显示：调用 SetVisibilityByName(..., true)。
注销：调用 Remove(...) / RemoveAll(...).

*/