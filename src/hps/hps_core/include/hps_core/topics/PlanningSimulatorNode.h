#pragma once

#include <cstddef>
#include <mutex>
#include <string>
#include <vector>

#include <autoware_msgs/msg/command.hpp>
#include <autoware_msgs/msg/lane.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Transform.h>

#include "hps_core/common/ManagedNode.hpp"

namespace hps
{

// 规划仿真节点：订阅 /final_waypoints（map 系规划路径），在无控制算法的情况下
// 驱动车辆沿路径行驶，用于规划输出的闭环仿真。
// 两种跟踪模式：
//   set_pose：经 /core/set_pose 离散推进（稳健，不依赖车辆状态机）。
//   command ：经 /command -> /algo/cmd 走真实控制链，需车辆处于 DRIVING 状态
//             才发布命令，未 DRIVING 时静默。
class PlanningSimulatorNode : public common::ManagedNode
{
public:
    PlanningSimulatorNode();
    ~PlanningSimulatorNode() override = default;

private:
    enum class TrackingMode
    {
        SetPose,
        Command
    };

    // set_pose 模式参数。
    struct SetPoseConfig
    {
        double move_interval_s = 0.5;
        double turn_speed_limit_rad = 0.15;
        double straight_acceleration_limit_mps2 = 0.15;
    };

    // command 模式（纯跟踪）参数。
    struct FollowerConfig
    {
        double lookahead_distance_m = 2.0; // 目标点距车的前瞻距离（m）
        double base_speed_mps = 3.0;       // 基础速度（m/s）
        double min_speed_mps = 1.0;        // 速度下限（m/s）
        double max_speed_mps = 6.0;        // 速度上限（m/s）
        double curvature_speed_gain = 2.0; // 曲率->速度缩放增益
        double command_rate_hz = 20.0;     // command 发布频率（Hz）
    };

    struct MotionConfig
    {
        TrackingMode tracking_mode = TrackingMode::SetPose;
        SetPoseConfig set_pose;
        FollowerConfig follower;
    };

    struct WaypointTarget
    {
        double x = 0.0;
        double y = 0.0;
        double curvature = 0.0; // 平滑曲率（来自 /final_waypoints 的 position.z）
    };

    bool LoadMotionConfig();
    bool LoadWorldToMapTransform();

    // 全局 RESET：重读 world->map 变换。
    void OnReset() override;

    void ConvertWorldPoseToMapPose(const geometry_msgs::msg::Pose& world_pose,
        double& x_map, double& y_map, double& yaw_map) const;
    geometry_msgs::msg::Pose ConvertMapPoseToWorldPose(double x_map, double y_map, double yaw_map) const;
    std::size_t FindNearestWaypointIndex(double x_map, double y_map) const;
    // command 模式：从最近点沿路径向前走，取距车 >= lookahead 且确在车前方的目标点。
    bool FindLookaheadTarget(double x_map, double y_map, double yaw_map, std::size_t& target_index) const;
    std::string TrackingModeToString(TrackingMode mode) const;
    TrackingMode ParseTrackingMode(const std::string& tracking_mode_raw) const;

    rclcpp::Subscription<autoware_msgs::msg::Lane>::SharedPtr final_waypoints_sub_;
    void OnFinalWaypoints(const autoware_msgs::msg::Lane::SharedPtr msg);

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sim_odom_sub_;
    void OnSimOdom(const nav_msgs::msg::Odometry::SharedPtr msg);

    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr racecar_state_sub_;
    void OnRacecarState(const std_msgs::msg::String::SharedPtr msg);

    rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr pose_pub_;
    rclcpp::Publisher<autoware_msgs::msg::Command>::SharedPtr command_pub_;
    rclcpp::TimerBase::SharedPtr command_timer_;
    void OnCommandTimer();

    void StopTrajectory();
    bool AdvanceSetPoseFromOdom(const geometry_msgs::msg::Pose& current_pose, geometry_msgs::msg::Pose& pose_to_publish);
    geometry_msgs::msg::Pose InterpolateSetPoseStep(const geometry_msgs::msg::Pose& current_pose,
        const WaypointTarget& target_waypoint) const;
    void PublishPose(const geometry_msgs::msg::Pose& pose);
    void PublishCommand(const autoware_msgs::msg::Command& command);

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

    // command 模式：车辆 DRIVING 状态门控（未 DRIVING 时静默不发命令）。
    bool is_driving_ = false;
    // 上一帧收到的 final_waypoints 是否为空（用于空路径告警去重）。
    bool last_received_empty_ = false;
};

} // namespace hps
