#pragma once

#include <mutex>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <ins_msgs/msg/ins_output.hpp>
#include "has_core/common/ManagedNode.hpp"

namespace has
{

class INSOutputMapPubNode : public common::ManagedNode
{
public:
    INSOutputMapPubNode();
    ~INSOutputMapPubNode() override = default;

private:
    void OnINSOutput(const ins_msgs::msg::INSOutput::SharedPtr msg);
    void PublishFromINSOutput(const ins_msgs::msg::INSOutput::SharedPtr msg);
    void InitializeOrigin(const ins_msgs::msg::INSOutput::SharedPtr msg);
    void ConvertToMapPose(const ins_msgs::msg::INSOutput::SharedPtr msg,
        geometry_msgs::msg::PoseStamped& pose_msg) const;

    static double WrapTo180(double angle_deg);

    rclcpp::Subscription<ins_msgs::msg::INSOutput>::SharedPtr ins_output_subscription_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr map_pose_publisher_;

    std::string input_topic_ = "/INSOutput";
    std::string output_topic_ = "/INSOutput/map_pose";
    std::string map_frame_id_ = "map";

    double earth_radius_m_ = 6378137.0;

    mutable std::mutex origin_mutex_;
    bool has_origin_ = false;
    double origin_latitude_deg_ = 0.0;
    double origin_longitude_deg_ = 0.0;
    double origin_altitude_m_ = 0.0;
    double origin_heading_deg_ = 0.0;
    double origin_pitch_deg_ = 0.0;
};

} // namespace has