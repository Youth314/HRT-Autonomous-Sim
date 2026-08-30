#pragma once

#include <string>

#include <rclcpp/rclcpp.hpp>
#include <foxglove_msgs/msg/scene_update.hpp>

#include "has_core/common/ManagedNode.hpp"
#include "has_core/common/TrackProvider.hpp"

namespace has
{

// 发布赛道锥桶的 Foxglove 3D 场景实体（低频）：读取 track.json，把静态锥桶以
// world 系 ModelPrimitive 形式发到 /core/cone_mesh（foxglove_msgs/msg/SceneUpdate）。
//
// 与车模节点（racecar_mesh_pub_node）分离：锥桶为静态场景，理论上发一次即可；
// publish_rate（默认 1 Hz）定时器兜底重发，保证后连接的 Foxglove 客户端也能看到。
// use_sim_time 下定时器/时钟随 /clock 冻结，暂停时停发。
class ConeMeshPubNode : public common::ManagedNode
{
public:
    ConeMeshPubNode();
    ~ConeMeshPubNode() override = default;

private:
    bool LoadTrackData();
    foxglove_msgs::msg::SceneEntity BuildConeEntity() const;
    void PublishConeEntity();

    rclcpp::Publisher<foxglove_msgs::msg::SceneUpdate>::SharedPtr scene_pub_;
    rclcpp::TimerBase::SharedPtr publish_timer_;

    std::string topic_name_ = "/core/cone_mesh"; // 发布话题名参数
    std::string frame_id_ = "world";
    int publish_rate_hz_ = 1;

    common::TrackProvider track_provider_;
};

} // namespace has
