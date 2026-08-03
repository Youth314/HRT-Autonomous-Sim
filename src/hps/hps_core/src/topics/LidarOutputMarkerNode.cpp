#include "hps_core/topics/LidarOutputMarkerNode.h"

#include <cmath>
#include <functional>
#include <string>

namespace hps
{

LidarOutputMarkerNode::LidarOutputMarkerNode()
: common::ManagedNode("lidar_output_marker_node")
{
    RCLCPP_DEBUG(this->get_logger(), "LidarOutputMarkerNode has been started.");

    this->declare_parameter<std::string>("input_topic", input_topic_);
    input_topic_ = this->get_parameter("input_topic").as_string();

    marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
        input_topic_ + "/markers", 10);

    lidar_output_sub_ = this->create_subscription<lidar_msgs::msg::LidarOutput>(
        input_topic_, 10,
        std::bind(&LidarOutputMarkerNode::OnLidarOutput, this, std::placeholders::_1));
}

std_msgs::msg::ColorRGBA LidarOutputMarkerNode::ResolveColor(int label) const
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

int LidarOutputMarkerNode::ResolveMarkerBaseId(
    const jsk_recognition_msgs::msg::BoundingBox& bbox, size_t fallback_index) const
{
    // 由 label + 位置做简易哈希，尽量保持跨帧稳定；异常时回退到索引。
    try
    {
        const long long qx = static_cast<long long>(std::llround(bbox.pose.position.x * 100.0));
        const long long qy = static_cast<long long>(std::llround(bbox.pose.position.y * 100.0));
        const long long qz = static_cast<long long>(std::llround(bbox.pose.position.z * 100.0));
        const std::string key = std::to_string(bbox.label) + "_" +
            std::to_string(qx) + "_" + std::to_string(qy) + "_" + std::to_string(qz);
        return static_cast<int>(std::hash<std::string>{}(key) & 0x3fffffff);
    }
    catch (...)
    {
        return static_cast<int>(fallback_index);
    }
}

void LidarOutputMarkerNode::OnLidarOutput(const lidar_msgs::msg::LidarOutput::SharedPtr msg)
{
    visualization_msgs::msg::MarkerArray marker_array;
    std::unordered_set<int> current_base_ids;

    for (size_t i = 0; i < msg->global_bounding_box_array.boxes.size(); ++i)
    {
        const auto& bbox = msg->global_bounding_box_array.boxes[i];
        const int marker_base_id = ResolveMarkerBaseId(bbox, i);
        current_base_ids.insert(marker_base_id);

        // bbox 立方体 marker
        visualization_msgs::msg::Marker bbox_marker;
        bbox_marker.header = msg->header;
        bbox_marker.ns = "lidar_output_box";
        bbox_marker.id = marker_base_id * 2;
        bbox_marker.type = visualization_msgs::msg::Marker::CUBE;
        bbox_marker.action = visualization_msgs::msg::Marker::ADD;
        bbox_marker.pose = bbox.pose;
        bbox_marker.scale = bbox.dimensions;
        bbox_marker.color = ResolveColor(bbox.label);
        // /lidar_output 为连续发布，设置短生命周期可避免异常中断时残留。
        bbox_marker.lifetime = rclcpp::Duration::from_seconds(0.5);
        marker_array.markers.push_back(bbox_marker);

        // 文本 marker，显示类别与 score
        visualization_msgs::msg::Marker text_marker;
        text_marker.header = msg->header;
        text_marker.ns = "lidar_output_text";
        text_marker.id = marker_base_id * 2 + 1;
        text_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        text_marker.action = visualization_msgs::msg::Marker::ADD;
        text_marker.pose = bbox.pose;
        text_marker.pose.position.z += 0.5;
        text_marker.scale.z = 0.25;
        text_marker.color.r = 1.0F;
        text_marker.color.g = 1.0F;
        text_marker.color.b = 1.0F;
        text_marker.color.a = 0.95F;
        text_marker.text = "cls=" + std::to_string(bbox.label) + " score=" + std::to_string(bbox.value);
        text_marker.lifetime = rclcpp::Duration::from_seconds(0.5);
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
        delete_bbox.header = msg->header;
        delete_bbox.ns = "lidar_output_box";
        delete_bbox.id = old_base_id * 2;
        delete_bbox.action = visualization_msgs::msg::Marker::DELETE;
        marker_array.markers.push_back(delete_bbox);

        visualization_msgs::msg::Marker delete_text;
        delete_text.header = msg->header;
        delete_text.ns = "lidar_output_text";
        delete_text.id = old_base_id * 2 + 1;
        delete_text.action = visualization_msgs::msg::Marker::DELETE;
        marker_array.markers.push_back(delete_text);
    }

    active_marker_base_ids_ = std::move(current_base_ids);
    marker_pub_->publish(marker_array);
}

} // namespace hps

