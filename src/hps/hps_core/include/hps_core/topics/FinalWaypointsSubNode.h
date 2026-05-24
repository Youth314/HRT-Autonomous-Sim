#pragma once

#include <cstddef>
#include <mutex>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <autoware_msgs/msg/command.hpp>
#include <autoware_msgs/msg/lane.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2/LinearMath/Transform.h>

namespace hps
{

class FinalWaypointsSubNode : public rclcpp::Node
{
public:
    FinalWaypointsSubNode();
    ~FinalWaypointsSubNode() override = default;

private:
    enum class TrackingMode
    {
        SetPose,
        Command
    };

    struct MotionConfig
    {
        TrackingMode tracking_mode = TrackingMode::SetPose;
        double move_interval_s = 0.5;
        double command_min_target_distance_m = 1.0;
        double command_min_speed_mps = 0.0;
        double command_max_speed_mps = 10.0;
        double set_pose_turn_speed_limit_rad = 0.15;
        double set_pose_straight_acceleration_limit_mps2 = 0.15;
    };

    struct WaypointTarget
    {
        double x = 0.0;
        double y = 0.0;
    };

    bool LoadMotionConfig();
    bool LoadWorldToMapTransform();
    std::string GetMotionConfigPath() const;
    std::string GetLaunchConfigPath() const;

    void ConvertWorldPoseToMapPose(const geometry_msgs::msg::Pose& world_pose,
        double& x_map, double& y_map, double& yaw_map) const;
    geometry_msgs::msg::Pose ConvertMapPoseToWorldPose(double x_map, double y_map, double yaw_map) const;
    double ResolveWaypointYawInMap(std::size_t waypoint_index, double fallback_yaw_map) const;
    std::size_t FindNearestWaypointIndex(double x_map, double y_map) const;
    bool FindNearestWaypointIndexWithMinDistance(double x_map, double y_map,
        double min_distance, std::size_t& nearest_index, double& nearest_distance) const;
    std::string TrackingModeToString(TrackingMode mode) const;
    TrackingMode ParseTrackingMode(const std::string& tracking_mode_raw) const;

    rclcpp::Subscription<autoware_msgs::msg::Lane>::SharedPtr final_waypoints_sub_;
    void OnFinalWaypoints(const autoware_msgs::msg::Lane::SharedPtr msg);

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sim_odom_sub_;
    void OnSimOdom(const nav_msgs::msg::Odometry::SharedPtr msg);

    rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr pose_pub_;
    rclcpp::Publisher<autoware_msgs::msg::Command>::SharedPtr command_pub_;
    rclcpp::TimerBase::SharedPtr motion_timer_;
    void OnMotionTimer();
    void OnSetPoseTimer();
    void OnCommandTimer();

    bool StartTrajectoryFromPose(const geometry_msgs::msg::Pose& start_pose, geometry_msgs::msg::Pose& pose_to_publish);
    void StopTrajectory();
    bool SelectSetPoseTargetFromCurrentPose(const geometry_msgs::msg::Pose& current_pose);
    bool AdvanceSetPoseFromOdom(const geometry_msgs::msg::Pose& current_pose, geometry_msgs::msg::Pose& pose_to_publish);
    geometry_msgs::msg::Pose InterpolateSetPoseStep(const geometry_msgs::msg::Pose& current_pose,
        const WaypointTarget& target_waypoint) const;
    void PublishPose(const geometry_msgs::msg::Pose &pose);
    void PublishCommand(const autoware_msgs::msg::Command &command);

    MotionConfig motion_config_;
    tf2::Transform t_world_map_;
    bool has_world_to_map_transform_ = false;

    std::mutex state_mutex_;
    std::vector<WaypointTarget> target_waypoints_;
    geometry_msgs::msg::Pose latest_sim_pose_;
    geometry_msgs::msg::Pose current_motion_pose_;
    bool has_latest_sim_pose_ = false;
    bool has_current_motion_pose_ = false;
    bool has_active_trajectory_ = false;
    bool waiting_for_start_pose_ = false;
    std::size_t next_waypoint_index_ = 0;
    double last_commanded_yaw_map_ = 0.0;
};

} // namespace hps
