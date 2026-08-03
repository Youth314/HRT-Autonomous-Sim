#include "hps_core/topics/SenseConeBBoxMarkerNode.h"

#include <string>

namespace hps
{

SenseConeBBoxMarkerNode::SenseConeBBoxMarkerNode()
: common::ManagedNode("sense_cone_bbox_marker_node")
{
    RCLCPP_DEBUG(this->get_logger(), "SenseConeBBoxMarkerNode has been started.");

    this->declare_parameter<std::string>("input_topic", input_topic_);
    input_topic_ = this->get_parameter("input_topic").as_string();

    marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
        input_topic_ + "/markers", 10);

    auto cone_bbox_qos = rclcpp::QoS(10).best_effort();
    cone_bbox_sub_ = this->create_subscription<jsk_recognition_msgs::msg::BoundingBoxArray>(
        input_topic_, cone_bbox_qos,
        std::bind(&SenseConeBBoxMarkerNode::OnSenseConeBBox, this, std::placeholders::_1));
}

std_msgs::msg::ColorRGBA SenseConeBBoxMarkerNode::ResolveColor(uint32_t label) const
{
    std_msgs::msg::ColorRGBA color;
    color.a = 0.85F;

    if (label == 0)
    {
        // red_cone
        color.r = 1.0F;
        color.g = 0.1F;
        color.b = 0.1F;
        return color;
    }
    if (label == 1)
    {
        // blue_cone
        color.r = 0.1F;
        color.g = 0.2F;
        color.b = 1.0F;
        return color;
    }
    if (label == 2)
    {
        // yellow_cone
        color.r = 1.0F;
        color.g = 0.9F;
        color.b = 0.1F;
        return color;
    }

    // unknown
    color.r = 0.6F;
    color.g = 0.6F;
    color.b = 0.6F;
    return color;
}

int SenseConeBBoxMarkerNode::ResolveMarkerBaseId(
    const jsk_recognition_msgs::msg::BoundingBox& box, size_t fallback_index) const
{
    int id = static_cast<int>(box.value);
    return (id > 0) ? id : static_cast<int>(fallback_index);
}

void SenseConeBBoxMarkerNode::OnSenseConeBBox(const jsk_recognition_msgs::msg::BoundingBoxArray::SharedPtr msg)
{
    visualization_msgs::msg::MarkerArray marker_array;
    std::unordered_set<int> current_base_ids;

    for (size_t i = 0; i < msg->boxes.size(); ++i)
    {
        const auto& box = msg->boxes[i];
        const int marker_base_id = ResolveMarkerBaseId(box, i);
        current_base_ids.insert(marker_base_id);

        // bbox 立方体 marker
        visualization_msgs::msg::Marker bbox_marker;
        bbox_marker.header.stamp = msg->header.stamp;
        bbox_marker.header.frame_id = "lidar";
        bbox_marker.ns = "sense_cone_bbox_box";
        bbox_marker.id = marker_base_id * 2;
        bbox_marker.type = visualization_msgs::msg::Marker::CUBE;
        bbox_marker.action = visualization_msgs::msg::Marker::ADD;
        bbox_marker.pose = box.pose;
        bbox_marker.scale = box.dimensions;
        bbox_marker.color = ResolveColor(box.label);
        // 防止上游短时丢帧时 marker 长时间残留
        bbox_marker.lifetime = rclcpp::Duration::from_seconds(0.3);
        marker_array.markers.push_back(bbox_marker);

        // 文本 marker，显示 id / class
        visualization_msgs::msg::Marker text_marker;
        text_marker.header.stamp = msg->header.stamp;
        text_marker.header.frame_id = "lidar";
        text_marker.ns = "sense_cone_bbox_text";
        text_marker.id = marker_base_id * 2 + 1;
        text_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        text_marker.action = visualization_msgs::msg::Marker::ADD;
        text_marker.pose = box.pose;
        text_marker.pose.position.z += 0.5;
        text_marker.scale.z = 0.25;
        text_marker.color.r = 1.0F;
        text_marker.color.g = 1.0F;
        text_marker.color.b = 1.0F;
        text_marker.color.a = 0.95F;
        text_marker.text = "id=" + std::to_string(static_cast<int>(box.value)) + " cls=" + std::to_string(box.label);
        text_marker.lifetime = rclcpp::Duration::from_seconds(0.3);
        marker_array.markers.push_back(text_marker);
    }

    // 对于当前帧不再存在的 marker，显式发送 DELETE，兼容不支持 DELETEALL 的可视化工具
    for (const int old_base_id : active_marker_base_ids_)
    {
        if (current_base_ids.find(old_base_id) != current_base_ids.end())
        {
            continue;
        }

        visualization_msgs::msg::Marker delete_bbox;
        delete_bbox.header.stamp = msg->header.stamp;
        delete_bbox.header.frame_id = "lidar";
        delete_bbox.ns = "sense_cone_bbox_box";
        delete_bbox.id = old_base_id * 2;
        delete_bbox.action = visualization_msgs::msg::Marker::DELETE;
        marker_array.markers.push_back(delete_bbox);

        visualization_msgs::msg::Marker delete_text;
        delete_text.header.stamp = msg->header.stamp;
        delete_text.header.frame_id = "lidar";
        delete_text.ns = "sense_cone_bbox_text";
        delete_text.id = old_base_id * 2 + 1;
        delete_text.action = visualization_msgs::msg::Marker::DELETE;
        marker_array.markers.push_back(delete_text);
    }

    active_marker_base_ids_ = std::move(current_base_ids);
    marker_pub_->publish(marker_array);
}

} // namespace hps
