#include <gz/sim/System.hh>
#include <gz/plugin/Register.hh>

#include <gz/sim/Model.hh>
#include <gz/sim/components/Pose.hh>

class HelloPlugin : public gz::sim::System,
                    public gz::sim::ISystemConfigure,
                    public gz::sim::ISystemPostUpdate
{
public:
    /// @brief 配置函数，在插件加载时调用一次，用于初始化插件
    /// @param entity 插件所在的实体
    /// @param sdf 插件的 SDF 元素，包含插件的参数配置
    /// @param ecm 实体组件管理器，可以用来访问和修改实体的组件
    /// @param eventMgr 事件管理器，可以用来订阅和发布事件
    void Configure(const gz::sim::Entity &entity,    // 挂载此插件的实体
                   const std::shared_ptr<const sdf::Element> &sdf,  // SDF 元素，用于读取参数
                   gz::sim::EntityComponentManager &ecm, // 实体的组件管理器，用于访问和修改实体的组件（如位置、速度等）
                   gz::sim::EventManager &eventMgr) override // 事件管理器，用于注册和处理事件（如碰撞、传感器触发等）
    {
        // 创建模型对象以便后续使用
        this->model = gz::sim::Model(entity);
        if(!this->model.Valid(ecm))
        {
            ignerr << "HelloPlugin should be attached to a model entity." << std::endl;
            return;
        }

        ignmsg << "HelloPlugin loaded!" << std::endl;
    }

    void PostUpdate(
        const gz::sim::UpdateInfo &info,
        const gz::sim::EntityComponentManager &ecm) override
    {
        // 获取模型的位姿
        auto pose = ecm.Component<gz::sim::components::Pose>(this->model.Entity());
        if(!pose)
        {
            ignwarn << "Model has no pose component." << std::endl;
            return;
        }

        printPosition(pose->Data().Pos());
    }


private:
    gz::sim::Model model;

    int counter = 0; // 用于控制输出频率
    /// @brief 输出模型位置的工具函数
    /// @param position 
    /// @param currentTime 
    /// @param interval 
    void printPosition(const gz::math::Vector3d &position, int interval = 100)
    {
        counter = (counter + 1) % interval;
        if (counter == 0)
        {
            ignmsg << "Model position: ["
                << position.X() << ", "
                << position.Y() << ", "
                << position.Z() << "]"
                << std::endl;
        }
    }
};

// 用于注册插件的宏
IGNITION_ADD_PLUGIN(
    HelloPlugin,
    gz::sim::System,
    gz::sim::ISystemConfigure,
    gz::sim::ISystemPostUpdate
)
