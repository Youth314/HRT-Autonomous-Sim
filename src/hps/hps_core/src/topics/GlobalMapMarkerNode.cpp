#include "hps_core/topics/GlobalMapMarkerNode.h"

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <functional>

#include <yaml-cpp/yaml.h>

#include <tf2/LinearMath/Quaternion.h>

#include "hps_core/common/TrackProvider.hpp"

namespace hps
{

GlobalMapMarkerNode::GlobalMapMarkerNode()
: Node("global_map_marker_node")
{
    RCLCPP_INFO(this->get_logger(), "GlobalMapMarkerNode has been started.");

    auto marker_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/core/global_map", marker_qos);

    if (!LoadMapData())
    {
        return;
    }
    if (!LoadWorldToMapTransform())
    {
        return;
    }

    RebuildCachedMarkerArray();
    PublishCachedMarkerArray();

    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / static_cast<double>(kPublishRateHz)));
    publish_timer_ = this->create_wall_timer(period, std::bind(&GlobalMapMarkerNode::PublishCachedMarkerArray, this));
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

    map_data_world_ = track_provider.GetCones(common::Frame::World);
    RCLCPP_INFO(this->get_logger(), "Loaded %zu cones from track json.", map_data_world_.size());
    return true;
}

bool GlobalMapMarkerNode::LoadWorldToMapTransform()
{
    const char* config_dir = std::getenv("HPS_CONFIG_DIR");
    if (config_dir == nullptr)
    {
        RCLCPP_ERROR(this->get_logger(), "HPS_CONFIG_DIR is not set, cannot build world->map transform.");
        return false;
    }

    try
    {
        const std::string launch_yaml_path = std::string(config_dir) + "/launch.yaml";
        const YAML::Node launch_config = YAML::LoadFile(launch_yaml_path);

        if (!launch_config["track"] || !launch_config["track"]["start_pose"])
        {
            RCLCPP_ERROR(this->get_logger(), "launch.yaml missing track.start_pose.");
            return false;
        }

        const YAML::Node start_pose = launch_config["track"]["start_pose"];
        const double x = start_pose["x"] ? start_pose["x"].as<double>() : 0.0;
        const double y = start_pose["y"] ? start_pose["y"].as<double>() : 0.0;
        const double z = start_pose["z"] ? start_pose["z"].as<double>() : 0.0;
        const double roll = start_pose["roll"] ? start_pose["roll"].as<double>() : 0.0;
        const double pitch = start_pose["pitch"] ? start_pose["pitch"].as<double>() : 0.0;
        const double yaw = start_pose["yaw"] ? start_pose["yaw"].as<double>() : 0.0;

        tf2::Quaternion q;
        q.setRPY(roll, pitch, yaw);
        t_world_map_ = tf2::Transform(q, tf2::Vector3(x, y, z));
        return true;
    }
    catch (const YAML::Exception& e)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to parse launch.yaml: %s", e.what());
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to load world->map transform: %s", e.what());
    }

    return false;
}

void GlobalMapMarkerNode::RebuildCachedMarkerArray()
{
    cached_marker_array_.markers.clear();

    const tf2::Transform t_map_world = t_world_map_.inverse();

    for (size_t i = 0; i < map_data_world_.size(); ++i)
    {
        const common::ConeRecord& cone_world = map_data_world_[i];
        const int marker_base_id = ResolveMarkerBaseId(cone_world, i);

        const tf2::Vector3 p_world(
            cone_world.pose.position.x,
            cone_world.pose.position.y,
            cone_world.pose.position.z);
        const tf2::Vector3 p_map = t_map_world * p_world;

        const tf2::Quaternion q_world(
            cone_world.pose.orientation.x,
            cone_world.pose.orientation.y,
            cone_world.pose.orientation.z,
            cone_world.pose.orientation.w);
        const tf2::Quaternion q_map = t_map_world.getRotation() * q_world;

        visualization_msgs::msg::Marker cone_marker;
        cone_marker.header.frame_id = "map";
        cone_marker.ns = "global_map_cone";
        cone_marker.id = marker_base_id * 2;
        cone_marker.type = visualization_msgs::msg::Marker::CYLINDER;
        cone_marker.action = visualization_msgs::msg::Marker::ADD;
        cone_marker.pose.position.x = p_map.x();
        cone_marker.pose.position.y = p_map.y();
        cone_marker.pose.position.z = p_map.z() + cone_world.size.z * 0.5;
        cone_marker.pose.orientation.x = q_map.x();
        cone_marker.pose.orientation.y = q_map.y();
        cone_marker.pose.orientation.z = q_map.z();
        cone_marker.pose.orientation.w = q_map.w();
        cone_marker.scale.x = cone_world.size.x;
        cone_marker.scale.y = cone_world.size.y;
        cone_marker.scale.z = cone_world.size.z;
        cone_marker.color = ResolveColor(cone_world.color);
        cached_marker_array_.markers.push_back(cone_marker);

        visualization_msgs::msg::Marker text_marker;
        text_marker.header.frame_id = "map";
        text_marker.ns = "global_map_text";
        text_marker.id = marker_base_id * 2 + 1;
        text_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        text_marker.action = visualization_msgs::msg::Marker::ADD;
        text_marker.pose.position.x = p_map.x();
        text_marker.pose.position.y = p_map.y();
        text_marker.pose.position.z = p_map.z() + cone_world.size.z + 0.2;
        text_marker.pose.orientation.w = 1.0;
        text_marker.scale.z = 0.2;
        text_marker.color.r = 1.0F;
        text_marker.color.g = 1.0F;
        text_marker.color.b = 1.0F;
        text_marker.color.a = 0.95F;
        text_marker.text = "id=" + std::to_string(cone_world.id) + " cls=" + ResolveLabelText(cone_world.color);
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
