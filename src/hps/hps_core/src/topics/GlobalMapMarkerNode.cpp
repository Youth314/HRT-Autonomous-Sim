#include "hps_core/topics/GlobalMapMarkerNode.h"

#include <chrono>
#include <cmath>
#include <functional>

#include "hps_core/common/MapTypesRos.hpp"
#include "hps_core/common/TrackProvider.hpp"

namespace hps
{

GlobalMapMarkerNode::GlobalMapMarkerNode()
: common::ManagedNode("global_map_marker_node")
{
    RCLCPP_DEBUG(this->get_logger(), "GlobalMapMarkerNode has been started.");

    auto marker_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    this->declare_parameter<std::string>("topic_name", topic_name_);
    topic_name_ = this->get_parameter("topic_name").as_string();
    marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(topic_name_, marker_qos);

    if (!LoadMapData())
    {
        return;
    }

    RebuildCachedMarkerArray();
    PublishCachedMarkerArray();

    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / static_cast<double>(kPublishRateHz)));
    publish_timer_ = rclcpp::create_timer(
        this->get_node_base_interface(), this->get_node_timers_interface(),
        this->get_clock(), rclcpp::Duration(period),
        std::bind(&GlobalMapMarkerNode::PublishCachedMarkerArray, this));
}

bool GlobalMapMarkerNode::LoadMapData()
{
    common::TrackProvider track_provider;
    const auto [ok, error] = track_provider.Load();
    if (!ok)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to load track map data: %s", error.c_str());
        return false;
    }

    // 直接取 map 系锥桶，坐标系换算由 TrackProvider 统一负责。
    map_data_map_ = track_provider.GetCones(common::Frame::Map);
    RCLCPP_INFO(this->get_logger(), "Loaded %zu cones from track json.", map_data_map_.size());
    return true;
}

void GlobalMapMarkerNode::RebuildCachedMarkerArray()
{
    cached_marker_array_.markers.clear();

    for (size_t i = 0; i < map_data_map_.size(); ++i)
    {
        const common::ConeRecord& cone = map_data_map_[i];
        const int marker_base_id = ResolveMarkerBaseId(cone, i);

        visualization_msgs::msg::Marker cone_marker;
        cone_marker.header.frame_id = "map";
        cone_marker.ns = "global_map_cone";
        cone_marker.id = marker_base_id * 2;
        cone_marker.type = visualization_msgs::msg::Marker::CYLINDER;
        cone_marker.action = visualization_msgs::msg::Marker::ADD;
        cone_marker.pose = common::ToRosPose(cone.pose);
        cone_marker.pose.position.z += cone.size.z * 0.5;
        cone_marker.scale = common::ToRosVector3(cone.size);
        cone_marker.color = ResolveColor(cone.color);
        cached_marker_array_.markers.push_back(cone_marker);

        visualization_msgs::msg::Marker text_marker;
        text_marker.header.frame_id = "map";
        text_marker.ns = "global_map_text";
        text_marker.id = marker_base_id * 2 + 1;
        text_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        text_marker.action = visualization_msgs::msg::Marker::ADD;
        text_marker.pose.position.x = cone.pose.position.x;
        text_marker.pose.position.y = cone.pose.position.y;
        text_marker.pose.position.z = cone.pose.position.z + cone.size.z + 0.2;
        text_marker.pose.orientation.w = 1.0;
        text_marker.scale.z = 0.2;
        text_marker.color.r = 1.0F;
        text_marker.color.g = 1.0F;
        text_marker.color.b = 1.0F;
        text_marker.color.a = 0.95F;
        text_marker.text = "id=" + std::to_string(cone.id) + " cls=" + ResolveLabelText(cone.color);
        cached_marker_array_.markers.push_back(text_marker);
    }
}

void GlobalMapMarkerNode::PublishCachedMarkerArray()
{
    const auto stamp = this->get_clock()->now();
    for (auto& marker : cached_marker_array_.markers)
    {
        marker.header.stamp = stamp;
    }
    marker_pub_->publish(cached_marker_array_);
}

std_msgs::msg::ColorRGBA GlobalMapMarkerNode::ResolveColor(common::ConeColor color_label) const
{
    std_msgs::msg::ColorRGBA color;
    color.a = 0.9F;

    if (color_label == common::ConeColor::Red)
    {
        color.r = 1.0F;
        color.g = 0.1F;
        color.b = 0.1F;
        return color;
    }
    if (color_label == common::ConeColor::Blue)
    {
        color.r = 0.1F;
        color.g = 0.2F;
        color.b = 1.0F;
        return color;
    }
    if (color_label == common::ConeColor::Yellow)
    {
        color.r = 1.0F;
        color.g = 0.9F;
        color.b = 0.1F;
        return color;
    }

    color.r = 0.6F;
    color.g = 0.6F;
    color.b = 0.6F;
    return color;
}

std::string GlobalMapMarkerNode::ResolveLabelText(common::ConeColor color) const
{
    if (color == common::ConeColor::Red)
    {
        return "red";
    }
    if (color == common::ConeColor::Blue)
    {
        return "blue";
    }
    if (color == common::ConeColor::Yellow)
    {
        return "yellow";
    }
    return "unknown";
}

int GlobalMapMarkerNode::ResolveMarkerBaseId(const common::ConeRecord& cone, size_t fallback_index) const
{
    if (cone.id != 0U)
    {
        return static_cast<int>(cone.id);
    }
    return static_cast<int>(fallback_index + 1);
}

} // namespace hps
