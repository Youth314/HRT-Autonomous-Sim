#include "has_core/topics/INSOutputMapPubNode.h"

#include <cmath>

#include <tf2/LinearMath/Quaternion.h>

namespace has
{
namespace
{

constexpr double kDegToRad = M_PI / 180.0;
constexpr double kMinCosLat = 1e-9;

} // namespace

INSOutputMapPubNode::INSOutputMapPubNode() : common::ManagedNode("ins_output_map_pub_node")
{
    RCLCPP_DEBUG(this->get_logger(), "INSOutputMapPubNode has been started.");

    this->declare_parameter<std::string>("input_topic", input_topic_);
    this->declare_parameter<std::string>("output_topic", output_topic_);
    this->declare_parameter<std::string>("map_frame_id", map_frame_id_);
    this->declare_parameter<double>("earth_radius_m", earth_radius_m_);

    input_topic_ = this->get_parameter("input_topic").as_string();
    output_topic_ = this->get_parameter("output_topic").as_string();
    map_frame_id_ = this->get_parameter("map_frame_id").as_string();
    earth_radius_m_ = this->get_parameter("earth_radius_m").as_double();

    if (earth_radius_m_ <= 0.0)
    {
        RCLCPP_WARN(this->get_logger(), "Invalid earth_radius_m=%.3f, fallback to 6378137.0.", earth_radius_m_);
        earth_radius_m_ = 6378137.0;
    }

    map_pose_publisher_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(output_topic_, 10);
    ins_output_subscription_ = this->create_subscription<ins_msgs::msg::INSOutput>(
        input_topic_, 10,
        std::bind(&INSOutputMapPubNode::OnINSOutput, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "Subscribing %s and publishing %s.",
        input_topic_.c_str(), output_topic_.c_str());
}

void INSOutputMapPubNode::OnINSOutput(const ins_msgs::msg::INSOutput::SharedPtr msg)
{
    PublishFromINSOutput(msg);
}

void INSOutputMapPubNode::PublishFromINSOutput(const ins_msgs::msg::INSOutput::SharedPtr msg)
{
    if (!msg)
    {
        return;
    }

    {
        std::lock_guard<std::mutex> lock(origin_mutex_);
        if (!has_origin_)
        {
            InitializeOrigin(msg);
        }
    }

    geometry_msgs::msg::PoseStamped pose_msg;
    pose_msg.header.stamp = msg->header.stamp;
    pose_msg.header.frame_id = map_frame_id_;

    ConvertToMapPose(msg, pose_msg);
    map_pose_publisher_->publish(pose_msg);
}

void INSOutputMapPubNode::InitializeOrigin(const ins_msgs::msg::INSOutput::SharedPtr msg)
{
    origin_latitude_deg_ = msg->latitude;
    origin_longitude_deg_ = msg->longitude;
    origin_altitude_m_ = msg->altitude;
    origin_heading_deg_ = msg->gnss_heading;
    origin_pitch_deg_ = msg->gnss_pitch;
    has_origin_ = true;

    RCLCPP_INFO(this->get_logger(),
        "Initialized map origin from first INSOutput: lat=%.8f, lon=%.8f, alt=%.3f, heading=%.3f, pitch=%.3f.",
        origin_latitude_deg_, origin_longitude_deg_, origin_altitude_m_, origin_heading_deg_, origin_pitch_deg_);
}

void INSOutputMapPubNode::ConvertToMapPose(const ins_msgs::msg::INSOutput::SharedPtr msg,
    geometry_msgs::msg::PoseStamped& pose_msg) const
{
    const double lat_rad = origin_latitude_deg_ * kDegToRad;
    const double cos_lat = std::cos(lat_rad);

    const double north_m = (msg->latitude - origin_latitude_deg_) * kDegToRad * earth_radius_m_;
    const double east_m = (std::abs(cos_lat) > kMinCosLat)
        ? (msg->longitude - origin_longitude_deg_) * kDegToRad * earth_radius_m_ * cos_lat
        : 0.0;
    const double up_m = msg->altitude - origin_altitude_m_;

    const double origin_yaw_rad = origin_heading_deg_ * kDegToRad;
    pose_msg.pose.position.x = east_m * std::cos(origin_yaw_rad) + north_m * std::sin(origin_yaw_rad);
    pose_msg.pose.position.y = -east_m * std::sin(origin_yaw_rad) + north_m * std::cos(origin_yaw_rad);
    pose_msg.pose.position.z = up_m;

    const double relative_yaw_deg = WrapTo180(msg->gnss_heading - origin_heading_deg_);
    const double relative_pitch_deg = WrapTo180(msg->gnss_pitch - origin_pitch_deg_);

    tf2::Quaternion q;
    q.setRPY(0.0, relative_pitch_deg * kDegToRad, relative_yaw_deg * kDegToRad);
    q.normalize();

    pose_msg.pose.orientation.x = q.x();
    pose_msg.pose.orientation.y = q.y();
    pose_msg.pose.orientation.z = q.z();
    pose_msg.pose.orientation.w = q.w();
}

double INSOutputMapPubNode::WrapTo180(double angle_deg)
{
    while (angle_deg > 180.0)
    {
        angle_deg -= 360.0;
    }
    while (angle_deg < -180.0)
    {
        angle_deg += 360.0;
    }
    return angle_deg;
}

} // namespace has