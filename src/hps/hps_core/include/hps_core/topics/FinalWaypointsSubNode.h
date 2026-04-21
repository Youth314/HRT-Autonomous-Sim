#pragma once

#include <cstddef>
#include <mutex>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <autoware_msgs/msg/lane.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <nav_msgs/msg/odometry.hpp>

namespace hps
{

class FinalWaypointsSubNode : public rclcpp::Node
{
public:
    FinalWaypointsSubNode();
    ~FinalWaypointsSubNode() override = default;

private:
    struct MotionConfig
    {
        double publish_rate_hz = 20.0;
        double linear_speed_mps = 1.0;
        double angular_speed_radps = 1.5;
        double waypoint_position_tolerance_m = 0.05;
        double waypoint_yaw_tolerance_rad = 0.03;
    };

    struct WaypointTarget
    {
        double x = 0.0;
        double y = 0.0;
        double yaw = 0.0;
    };

    bool LoadMotionConfig();
    std::string GetMotionConfigPath() const;

    rclcpp::Subscription<autoware_msgs::msg::Lane>::SharedPtr final_waypoints_sub_;
    void OnFinalWaypoints(const autoware_msgs::msg::Lane::SharedPtr msg);

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sim_odom_sub_;
    void OnSimOdom(const nav_msgs::msg::Odometry::SharedPtr msg);

    rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr pose_pub_;
    rclcpp::TimerBase::SharedPtr motion_timer_;
    void OnMotionTimer();

    bool StartTrajectoryFromPose(const geometry_msgs::msg::Pose& start_pose);
    void StopTrajectory();
    void PublishPose(const geometry_msgs::msg::Pose &pose);

    MotionConfig motion_config_;

    std::mutex state_mutex_;
    std::vector<WaypointTarget> target_waypoints_;
    geometry_msgs::msg::Pose latest_sim_pose_;
    geometry_msgs::msg::Pose current_motion_pose_;
    bool has_latest_sim_pose_ = false;
    bool has_current_motion_pose_ = false;
    bool has_active_trajectory_ = false;
    bool waiting_for_start_pose_ = false;
    std::size_t current_waypoint_index_ = 0;
    double fixed_roll_ = 0.0;
    double fixed_pitch_ = 0.0;
    double fixed_z_ = 0.0;
};

} // namespace hps
