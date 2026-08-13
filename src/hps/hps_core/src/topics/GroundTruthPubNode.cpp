#include "hps_core/topics/GroundTruthPubNode.h"

#include <chrono>
#include <functional>

#include "hps_core/common/MapTypesRos.hpp"

namespace hps
{

GroundTruthPubNode::GroundTruthPubNode() : common::ManagedNode("ground_truth_pub_node")
{
    RCLCPP_DEBUG(this->get_logger(), "GroundTruthPubNode has been started.");

    topic_name_ = this->DeclareTopicName(topic_name_);
    publish_rate_hz_ = this->DeclarePublishRate(publish_rate_hz_);

    if (!LoadTrackData())
    {
        // 赛道加载失败不中止：定时器照常建立，但锥桶地图为空。
        RCLCPP_ERROR(this->get_logger(), "Track loading failed; ground truth cone map will be empty.");
        return;
    }

    // 静态地图，transient_local 保证后连接的订阅者立即可得。
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    bbox_pub_ = this->create_publisher<jsk_recognition_msgs::msg::BoundingBoxArray>(topic_name_, qos);

    const double period_s = 1.0 / static_cast<double>(publish_rate_hz_);
    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(period_s));
    publish_timer_ = rclcpp::create_timer(
        this->get_node_base_interface(), this->get_node_timers_interface(),
        this->get_clock(), rclcpp::Duration(period),
        std::bind(&GroundTruthPubNode::PublishConeMap, this));

    RCLCPP_INFO(this->get_logger(), "Publishing ground truth cone map on %s (%d Hz).",
        topic_name_.c_str(), publish_rate_hz_);
}

bool GroundTruthPubNode::LoadTrackData()
{
    const auto [ok, error] = track_provider_.Load();
    if (!ok)
    {
        RCLCPP_ERROR(this->get_logger(), "TrackProvider load failed: %s", error.c_str());
        return false;
    }
    RCLCPP_INFO(this->get_logger(), "Loaded %zu cones from track json.",
        track_provider_.GetCones(common::Frame::Map).size());
    return true;
}

void GroundTruthPubNode::OnReset()
{
    // 全局 RESET：重读 TrackProvider，刷新 map 系锥桶（1Hz 定时器下次生效）。
    if (!LoadTrackData())
    {
        RCLCPP_ERROR(this->get_logger(), "Track reload failed on reset; keeping previous cone map.");
    }
}

void GroundTruthPubNode::PublishConeMap()
{
    // use_sim_time 下节点时钟即 sim 时间：/clock 未就绪时 now()==0，跳过避免发零戳消息。
    if (this->now().nanoseconds() <= 0)
    {
        return;
    }

    jsk_recognition_msgs::msg::BoundingBoxArray msg;
    msg.header.frame_id = "map";
    msg.header.stamp = this->now();
    msg.boxes.reserve(track_provider_.GetCones(common::Frame::Map).size());

    // 字段约定与 /sense_cone_bbox 完全一致，可直接作为感知检测的真值基准：
    // pose=锥桶 map 系位姿，dimensions=锥桶尺寸，label=LabelOf(color)，value=cone.id。
    for (const common::ConeRecord& cone : track_provider_.GetCones(common::Frame::Map))
    {
        jsk_recognition_msgs::msg::BoundingBox box;
        box.header = msg.header;
        box.pose = common::ToRosPose(cone.pose);
        box.dimensions = common::ToRosVector3(cone.size);
        box.label = static_cast<uint32_t>(common::LabelOf(cone.color));
        box.value = static_cast<float>(cone.id);
        msg.boxes.push_back(box);
    }

    bbox_pub_->publish(msg);
}

} // namespace hps
