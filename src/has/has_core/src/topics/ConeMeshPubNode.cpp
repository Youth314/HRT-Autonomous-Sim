#include "has_core/topics/ConeMeshPubNode.h"

#include <algorithm>
#include <chrono>
#include <functional>

#include <geometry_msgs/msg/pose.hpp>

#include "has_core/common/SceneMeshUtils.hpp"

namespace has
{

ConeMeshPubNode::ConeMeshPubNode() : common::ManagedNode("cone_mesh_pub_node")
{
    RCLCPP_DEBUG(this->get_logger(), "ConeMeshPubNode has been started.");

    this->declare_parameter<std::string>("topic_name", topic_name_);
    this->declare_parameter<std::string>("frame_id", frame_id_);
    this->declare_parameter<int>("publish_rate", publish_rate_hz_);
    topic_name_ = this->get_parameter("topic_name").as_string();
    frame_id_ = this->get_parameter("frame_id").as_string();
    publish_rate_hz_ = this->get_parameter("publish_rate").as_int();

    scene_pub_ = this->create_publisher<foxglove_msgs::msg::SceneUpdate>(topic_name_, 10);

    if (!LoadTrackData())
    {
        // 赛道加载失败不中止：定时器照常建立，但锥桶实体为空。
        RCLCPP_ERROR(this->get_logger(), "Track loading failed; cone meshes will be empty.");
    }

    const double period_s = 1.0 / static_cast<double>(std::max(publish_rate_hz_, 1));
    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(period_s));
    publish_timer_ = rclcpp::create_timer(
        this->get_node_base_interface(), this->get_node_timers_interface(),
        this->get_clock(), rclcpp::Duration(period),
        std::bind(&ConeMeshPubNode::PublishConeEntity, this));

    RCLCPP_INFO(this->get_logger(), "Publishing cone meshes on %s (frame %s, %d Hz).",
        topic_name_.c_str(), frame_id_.c_str(), publish_rate_hz_);
}

bool ConeMeshPubNode::LoadTrackData()
{
    const auto [ok, error] = track_provider_.Load();
    if (!ok)
    {
        RCLCPP_ERROR(this->get_logger(), "TrackProvider load failed: %s", error.c_str());
        return false;
    }
    RCLCPP_INFO(this->get_logger(), "Loaded %zu cones from track json.",
        track_provider_.GetCones(common::Frame::World).size());
    return true;
}

foxglove_msgs::msg::SceneEntity ConeMeshPubNode::BuildConeEntity() const
{
    foxglove_msgs::msg::SceneEntity entity;
    entity.timestamp = this->now();
    entity.frame_id = frame_id_;
    entity.id = "has_cones";
    entity.lifetime.sec = 0;
    entity.lifetime.nanosec = 0;
    entity.frame_locked = true;

    for (const auto& cone : track_provider_.GetCones(common::Frame::World))
    {
        geometry_msgs::msg::Pose pose;
        pose.position.x = cone.pose.position.x;
        pose.position.y = cone.pose.position.y;
        pose.position.z = cone.pose.position.z;
        pose.orientation.x = cone.pose.orientation.x;
        pose.orientation.y = cone.pose.orientation.y;
        pose.orientation.z = cone.pose.orientation.z;
        pose.orientation.w = cone.pose.orientation.w;
        foxglove_msgs::msg::ModelPrimitive model =
            scene_mesh_utils::MakeModel(pose, scene_mesh_utils::ConeModelUrl(cone));
        // 显式上色：避免 Foxglove 不解析 DAE 内嵌材质时锥桶显示为灰色。
        // 颜色取 DAE diffuse 值，与 Gazebo 渲染一致。
        model.override_color = true;
        model.color = scene_mesh_utils::ConeColorOf(cone.color);
        entity.models.push_back(model);
    }

    return entity;
}

void ConeMeshPubNode::PublishConeEntity()
{
    // use_sim_time 下节点时钟即 sim 时间：/clock 未就绪时 now()==0，跳过避免发零戳消息。
    if (this->now().nanoseconds() <= 0)
    {
        return;
    }
    foxglove_msgs::msg::SceneUpdate update;
    update.entities.push_back(BuildConeEntity());
    scene_pub_->publish(update);
}

} // namespace has
