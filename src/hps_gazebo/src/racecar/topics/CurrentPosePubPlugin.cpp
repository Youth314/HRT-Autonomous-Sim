#include "hps_gazebo/racecar/topics/CurrentPosePubPlugin.h"

void CurrentPosePubPlugin::Configure(const gz::sim::Entity &entity,
                                  const std::shared_ptr<const sdf::Element> &sdf,
                                  gz::sim::EntityComponentManager &ecm,
                                  gz::sim::EventManager &eventMgr)
{
    // 避免未使用参数的编译警告
    (void)sdf;
    (void)eventMgr;

    model_ = gz::sim::Model(entity);

    this->node_ = std::make_shared<gz::transport::Node>();

    std::string entityName = model_.Name(ecm);
    
    this->pub_ = this->node_->Advertise<gz::msgs::Odometry>("/sim/current_pose");

    if(sdf && sdf->HasElement("pub_rate_hz"))
    { // 如果 SDF 中指定了发布频率，则覆盖默认值
        this->pubRateHz = sdf->Get<int>("pub_rate_hz");
    }
}

void CurrentPosePubPlugin::PostUpdate(const gz::sim::UpdateInfo &info,
                                   const gz::sim::EntityComponentManager &ecm)
{
    if(info.paused)
    {
        return; // 仿真暂停时不发布
    }

    // 控制发布频率
    if(this->lastSimTime.count() < 0)
    {
        this->lastSimTime = info.simTime;
        return;
    }
    if(std::chrono::duration<double>(info.simTime - this->lastSimTime).count() < 1.0 / this->pubRateHz)
    {
        return; // 距离上次发布还不到一个周期则跳过发布
    }
    this->lastSimTime = info.simTime;

    auto poseComp = ecm.Component<gz::sim::components::Pose>(model_.Entity());
    if(poseComp)
    {
        // ===== 2. 填充 Odometry =====
        gz::msgs::Odometry msg;

        // --- 时间 ---
        auto *header = msg.mutable_header();
        auto total_nsec = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
        auto sec = total_nsec / 1000000000;
        auto nsec = total_nsec % 1000000000;
        header->mutable_stamp()->set_sec(sec);
        header->mutable_stamp()->set_nsec(nsec);

        // --- frame_id ---
        auto *frame = header->add_data();
        frame->set_key("frame_id");
        frame->add_value("sim");

        // --- pose ---
        auto *pose_msg = msg.mutable_pose();
        auto pose = poseComp->Data();
        // ===== position =====
        pose_msg->mutable_position()->set_x(pose.Pos().X());
        pose_msg->mutable_position()->set_y(pose.Pos().Y());
        pose_msg->mutable_position()->set_z(pose.Pos().Z());

        // ===== orientation =====
        auto rot = pose.Rot();
        pose_msg->mutable_orientation()->set_x(rot.X());
        pose_msg->mutable_orientation()->set_y(rot.Y());
        pose_msg->mutable_orientation()->set_z(rot.Z());
        pose_msg->mutable_orientation()->set_w(rot.W());
        // 发布位姿消息
        this->pub_.Publish(msg);
    }

    
}