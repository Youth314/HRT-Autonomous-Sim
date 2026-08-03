#pragma once

#include <nlohmann/json.hpp>

#include <autoware_msgs/msg/lane.hpp>

#include "hps_core/common/ManagedNode.hpp"

namespace hps
{

class FinalWaypointsPubNode : public common::ManagedNode
{
public:
    FinalWaypointsPubNode();
    ~FinalWaypointsPubNode() override = default;

private:
    // 从 JSON 文件中解析路径点，并填充到 final_waypoints_msg_ 中
    autoware_msgs::msg::Lane final_waypoints_msg_;
    void ParseWaypointsFromJson(const std::string &json_file, std::vector<autoware_msgs::msg::Waypoint> &waypoints);
    // 发布 /final_waypoints
    rclcpp::Publisher<autoware_msgs::msg::Lane>::SharedPtr final_waypoints_pub_;
    void PublishFinalWaypoints(const std::vector<autoware_msgs::msg::Waypoint> &waypoints);

};

} // namespace hps
