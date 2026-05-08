#include "hps_core/topics/SenseConeBBoxMarkerNode.h"

#include <string>

namespace hps
{

SenseConeBBoxMarkerNode::SenseConeBBoxMarkerNode()
: Node("sense_cone_bbox_marker_node")
{
    RCLCPP_INFO(this->get_logger(), "SenseConeBBoxMarkerNode has been started.");

    marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/sense_cone_bbox/markers", 10);

    cone_bbox_sub_ = this->create_subscription<vision_msgs::msg::Detection3DArray>(
        "/sense_cone_bbox", 10,
        std::bind(&SenseConeBBoxMarkerNode::OnSenseConeBBox, this, std::placeholders::_1));
}

std_msgs::msg::ColorRGBA SenseConeBBoxMarkerNode::ResolveColor(const std::string& class_id) const
{
    std_msgs::msg::ColorRGBA color;
    color.a = 0.85F;

    if (class_id == "0")
    {
        // red_cone
        color.r = 1.0F;
        color.g = 0.1F;
        color.b = 0.1F;
        return color;
    }
    if (class_id == "1")
    {
        // blue_cone
        color.r = 0.1F;
        color.g = 0.2F;
        color.b = 1.0F;
        return color;
    }
    if (class_id == "2")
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

int SenseConeBBoxMarkerNode::ResolveMarkerBaseId(const vision_msgs::msg::Detection3D& detection, size_t fallback_index) const
{
    // 优先复用 detection.id，保证同一目标在跨帧时 marker id 尽量稳定
    try
    {
        return std::stoi(detection.id);
    }
    catch (...)
    {
        return static_cast<int>(fallback_index);
    }
}

void SenseConeBBoxMarkerNode::OnSenseConeBBox(const vision_msgs::msg::Detection3DArray::SharedPtr msg)
{
    visualization_msgs::msg::MarkerArray marker_array;
    std::unordered_set<int> current_base_ids;

    for (size_t i = 0; i < msg->detections.size(); ++i)
    {
        const auto& detection = msg->detections[i];
        const int marker_base_id = ResolveMarkerBaseId(detection, i);
        current_base_ids.insert(marker_base_id);

        std::string class_id = "100";
        double score = 0.0;
        if (!detection.results.empty())
        {
            class_id = detection.results[0].hypothesis.class_id;
            score = detection.results[0].hypothesis.score;
        }

        // bbox 立方体 marker
        visualization_msgs::msg::Marker bbox_marker;
        bbox_marker.header.stamp = msg->header.stamp;
        bbox_marker.header.frame_id = "lidar";
        bbox_marker.ns = "sense_cone_bbox_box";
        bbox_marker.id = marker_base_id * 2;
        bbox_marker.type = visualization_msgs::msg::Marker::CUBE;
        bbox_marker.action = visualization_msgs::msg::Marker::ADD;
        bbox_marker.pose = detection.bbox.center;
        bbox_marker.scale = detection.bbox.size;
        bbox_marker.color = ResolveColor(class_id);
        // 防止上游短时丢帧时 marker 长时间残留
        bbox_marker.lifetime = rclcpp::Duration::from_seconds(0.3);
        marker_array.markers.push_back(bbox_marker);

        // 文本 marker，显示 id / class / score
        visualization_msgs::msg::Marker text_marker;
        text_marker.header.stamp = msg->header.stamp;
        text_marker.header.frame_id = "lidar";
        text_marker.ns = "sense_cone_bbox_text";
        text_marker.id = marker_base_id * 2 + 1;
        text_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        text_marker.action = visualization_msgs::msg::Marker::ADD;
        text_marker.pose = detection.bbox.center;
        text_marker.pose.position.z += 0.5;
        text_marker.scale.z = 0.25;
        text_marker.color.r = 1.0F;
        text_marker.color.g = 1.0F;
        text_marker.color.b = 1.0F;
        text_marker.color.a = 0.95F;
        text_marker.text = "id=" + detection.id + " cls=" + class_id + " score=" + std::to_string(score);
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
