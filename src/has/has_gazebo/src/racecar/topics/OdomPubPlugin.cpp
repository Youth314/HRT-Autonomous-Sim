#include "has_gazebo/racecar/topics/OdomPubPlugin.h"

#include <gz/msgs/odometry.pb.h>

#include <cmath>

void OdomPubPlugin::Configure(const gz::sim::Entity& entity,
                              const std::shared_ptr<const sdf::Element>& sdf,
                              gz::sim::EntityComponentManager& ecm,
                              gz::sim::EventManager& eventMgr) {
    // 避免未使用参数的编译警告
    (void) sdf;
    (void) eventMgr;

    model_ = gz::sim::Model(entity);

    this->node_ = std::make_shared<gz::transport::Node>();

    std::string entityName = model_.Name(ecm);

    this->pub_ = this->node_->Advertise<gz::msgs::Odometry>("/sim/odom");

    if (sdf && sdf->HasElement("pub_rate_hz")) { // 如果 SDF 中指定了发布频率，则覆盖默认值
        this->pubRateHz = sdf->Get<int>("pub_rate_hz");
    }
}

void OdomPubPlugin::PostUpdate(const gz::sim::UpdateInfo& info,
                               const gz::sim::EntityComponentManager& ecm) {
    if (info.paused) {
        return; // 仿真暂停时不发布
    }

    // 控制发布频率
    if (this->lastSimTime.count() < 0) {
        this->lastSimTime = info.simTime;
        return;
    }

    const double dt = std::chrono::duration<double>(info.simTime - this->lastSimTime).count();
    if (dt < 1.0 / this->pubRateHz) {
        return; // 距离上次发布还不到一个周期则跳过发布
    }

    auto poseComp = ecm.Component<gz::sim::components::Pose>(model_.Entity());
    if (poseComp) {
        // ===== 2. 填充 Odometry =====
        gz::msgs::Odometry msg;

        // --- 时间 ---
        auto* header = msg.mutable_header();
        auto total_nsec =
            std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
        auto sec = total_nsec / 1000000000;
        auto nsec = total_nsec % 1000000000;
        header->mutable_stamp()->set_sec(sec);
        header->mutable_stamp()->set_nsec(nsec);

        // --- frame_id ---
        auto* frame = header->add_data();
        frame->set_key("frame_id");
        frame->add_value("world");

        // --- pose ---
        auto* pose_msg = msg.mutable_pose();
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

        // --- twist（差分估速）---
        auto* twist_msg = msg.mutable_twist();
        double vx = 0.0;
        double vy = 0.0;
        double vz = 0.0;
        double yawRate = 0.0;

        if (this->hasLastPublishedPose_ && dt > 1e-9) {
            vx = (pose.Pos().X() - this->lastPublishedPose_.Pos().X()) / dt;
            vy = (pose.Pos().Y() - this->lastPublishedPose_.Pos().Y()) / dt;
            vz = (pose.Pos().Z() - this->lastPublishedPose_.Pos().Z()) / dt;

            const double currentYaw = pose.Rot().Yaw();
            const double lastYaw = this->lastPublishedPose_.Rot().Yaw();
            const double dYaw =
                std::atan2(std::sin(currentYaw - lastYaw), std::cos(currentYaw - lastYaw));
            yawRate = dYaw / dt;
        }

        twist_msg->mutable_linear()->set_x(vx);
        twist_msg->mutable_linear()->set_y(vy);
        twist_msg->mutable_linear()->set_z(vz);
        twist_msg->mutable_angular()->set_x(0.0);
        twist_msg->mutable_angular()->set_y(0.0);
        twist_msg->mutable_angular()->set_z(yawRate);

        this->lastPublishedPose_ = pose;
        this->hasLastPublishedPose_ = true;
        this->lastSimTime = info.simTime;

        // 发布位姿消息
        this->pub_.Publish(msg);
    }
}
