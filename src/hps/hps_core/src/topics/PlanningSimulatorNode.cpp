#include "hps_core/topics/PlanningSimulatorNode.h"
#include "hps_core/common/TrackProvider.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <limits>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

namespace hps
{
namespace
{

constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * 3.14159265358979323846;
constexpr double kSetPoseReachThreshold = 0.01;

double NormalizeAngle(double angle)
{
    while (angle > 3.14159265358979323846)
    {
        angle -= kTwoPi;
    }
    while (angle < -3.14159265358979323846)
    {
        angle += kTwoPi;
    }
    return angle;
}

std::string ToLower(std::string text)
{
    for (char& ch : text)
    {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    return text;
}

} // namespace

PlanningSimulatorNode::PlanningSimulatorNode() : common::ManagedNode("planning_simulator_node")
{
    RCLCPP_DEBUG(this->get_logger(), "PlanningSimulatorNode has been started.");
    t_world_map_.setIdentity();

    if (!LoadMotionConfig())
    {
        RCLCPP_WARN(this->get_logger(),
            "Failed to load planning_simulator motion config, use built-in defaults.");
    }
    if (!LoadWorldToMapTransform())
    {
        RCLCPP_ERROR(this->get_logger(),
            "Failed to load world<-map transform from launch.yaml, waypoint tracking will stay disabled.");
    }

    // 订阅规划路径（map 系）。
    final_waypoints_sub_ = this->create_subscription<autoware_msgs::msg::Lane>(
        "/final_waypoints", 10,
        std::bind(&PlanningSimulatorNode::OnFinalWaypoints, this, std::placeholders::_1));

    // 订阅仿真 odom，作为轨迹跟踪 / 插值起点。
    sim_odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/sim/odom", 10,
        std::bind(&PlanningSimulatorNode::OnSimOdom, this, std::placeholders::_1));

    // 订阅车辆状态：command 模式仅在 DRIVING 状态下发布命令（未 DRIVING 静默）。
    racecar_state_sub_ = this->create_subscription<std_msgs::msg::String>(
        "/core/racecar_state", 10,
        std::bind(&PlanningSimulatorNode::OnRacecarState, this, std::placeholders::_1));

    // 发布 /core/set_pose：set_pose 模式下 Gazebo 插件将车辆加载到该位姿。
    pose_pub_ = this->create_publisher<geometry_msgs::msg::Pose>("/core/set_pose", 10);

    // Command 模式下发布给 CommandSubNode，再由其转换到 /algo/cmd。
    command_pub_ = this->create_publisher<autoware_msgs::msg::Command>("/command", 10);

    // command 模式独立高频定时器；set_pose 模式由 /sim/odom 回调驱动。
    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / motion_config_.follower.command_rate_hz));
    command_timer_ = rclcpp::create_timer(
        this->get_node_base_interface(), this->get_node_timers_interface(),
        this->get_clock(), rclcpp::Duration(period),
        std::bind(&PlanningSimulatorNode::OnCommandTimer, this));

    RCLCPP_INFO(this->get_logger(),
        "Using tracking_mode=%s, command_rate=%.1f Hz.",
        TrackingModeToString(motion_config_.tracking_mode).c_str(),
        motion_config_.follower.command_rate_hz);
}

bool PlanningSimulatorNode::LoadMotionConfig()
{
    auto config_opt = LoadPackageYaml("hps_core", "planning_simulator.yaml");
    if (!config_opt)
    {
        return false;
    }
    const YAML::Node config = *config_opt;

    if (!config["motion"])
    {
        RCLCPP_ERROR(this->get_logger(), "planning_simulator.yaml missing key: motion");
        return false;
    }

    const auto read_double = [](const YAML::Node& node, const char* key, double fallback) {
        const YAML::Node value = node[key];
        if (!value.IsDefined())
        {
            return fallback;
        }
        try
        {
            return value.as<double>();
        }
        catch (const std::exception&)
        {
            return fallback;
        }
    };

    try
    {
        const YAML::Node motion = config["motion"];
        motion_config_.tracking_mode = ParseTrackingMode(motion["tracking_mode"].as<std::string>());

        // set_pose 模式参数
        const YAML::Node sp = motion["set_pose"];
        if (sp)
        {
            motion_config_.set_pose.move_interval_s =
                read_double(sp, "move_interval_s", motion_config_.set_pose.move_interval_s);
            motion_config_.set_pose.turn_speed_limit_rad =
                read_double(sp, "turn_speed_limit_rad", motion_config_.set_pose.turn_speed_limit_rad);
            motion_config_.set_pose.straight_acceleration_limit_mps2 =
                read_double(sp, "straight_acceleration_limit_mps2",
                    motion_config_.set_pose.straight_acceleration_limit_mps2);
        }

        // command 模式（纯跟踪）参数
        const YAML::Node fl = motion["follower"];
        if (fl)
        {
            motion_config_.follower.lookahead_distance_m =
                read_double(fl, "lookahead_distance_m", motion_config_.follower.lookahead_distance_m);
            motion_config_.follower.base_speed_mps =
                read_double(fl, "base_speed_mps", motion_config_.follower.base_speed_mps);
            motion_config_.follower.min_speed_mps =
                read_double(fl, "min_speed_mps", motion_config_.follower.min_speed_mps);
            motion_config_.follower.max_speed_mps =
                read_double(fl, "max_speed_mps", motion_config_.follower.max_speed_mps);
            motion_config_.follower.curvature_speed_gain =
                read_double(fl, "curvature_speed_gain", motion_config_.follower.curvature_speed_gain);
            motion_config_.follower.command_rate_hz =
                read_double(fl, "command_rate_hz", motion_config_.follower.command_rate_hz);
        }
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to parse planning_simulator.yaml: %s", e.what());
        return false;
    }

    // 参数合理性校验与回退
    if (motion_config_.set_pose.move_interval_s <= 0.0)
    {
        RCLCPP_WARN(this->get_logger(), "Invalid set_pose.move_interval_s=%.3f, fallback to 0.5 s.",
            motion_config_.set_pose.move_interval_s);
        motion_config_.set_pose.move_interval_s = 0.5;
    }
    if (motion_config_.set_pose.turn_speed_limit_rad < 0.0)
    {
        RCLCPP_WARN(this->get_logger(), "Invalid set_pose.turn_speed_limit_rad=%.3f, fallback to 0.15 rad.",
            motion_config_.set_pose.turn_speed_limit_rad);
        motion_config_.set_pose.turn_speed_limit_rad = 0.15;
    }
    if (motion_config_.set_pose.straight_acceleration_limit_mps2 < 0.0)
    {
        RCLCPP_WARN(this->get_logger(),
            "Invalid set_pose.straight_acceleration_limit_mps2=%.3f, fallback to 0.15 m.",
            motion_config_.set_pose.straight_acceleration_limit_mps2);
        motion_config_.set_pose.straight_acceleration_limit_mps2 = 0.15;
    }
    if (motion_config_.follower.command_rate_hz <= 0.0)
    {
        RCLCPP_WARN(this->get_logger(), "Invalid follower.command_rate_hz=%.3f, fallback to 20 Hz.",
            motion_config_.follower.command_rate_hz);
        motion_config_.follower.command_rate_hz = 20.0;
    }
    if (motion_config_.follower.lookahead_distance_m <= 0.0)
    {
        RCLCPP_WARN(this->get_logger(), "Invalid follower.lookahead_distance_m=%.3f, fallback to 2.0 m.",
            motion_config_.follower.lookahead_distance_m);
        motion_config_.follower.lookahead_distance_m = 2.0;
    }
    if (motion_config_.follower.base_speed_mps < 0.0 || motion_config_.follower.min_speed_mps < 0.0 ||
        motion_config_.follower.max_speed_mps < motion_config_.follower.min_speed_mps)
    {
        RCLCPP_WARN(this->get_logger(),
            "Invalid speed bounds (base=%.2f, min=%.2f, max=%.2f), clamp.",
            motion_config_.follower.base_speed_mps,
            motion_config_.follower.min_speed_mps,
            motion_config_.follower.max_speed_mps);
        motion_config_.follower.base_speed_mps = std::max(0.0, motion_config_.follower.base_speed_mps);
        motion_config_.follower.min_speed_mps = std::max(0.0, motion_config_.follower.min_speed_mps);
        motion_config_.follower.max_speed_mps =
            std::max(motion_config_.follower.max_speed_mps, motion_config_.follower.min_speed_mps);
    }

    RCLCPP_INFO(this->get_logger(), "Loaded motion config from planning_simulator.yaml");
    return true;
}

std::string PlanningSimulatorNode::TrackingModeToString(TrackingMode mode) const
{
    switch (mode)
    {
        case TrackingMode::SetPose:
            return "set_pose";
        case TrackingMode::Command:
            return "command";
        default:
            return "set_pose";
    }
}

PlanningSimulatorNode::TrackingMode PlanningSimulatorNode::ParseTrackingMode(
    const std::string& tracking_mode_raw) const
{
    const std::string mode = ToLower(tracking_mode_raw);
    if (mode == "set_pose" || mode == "setpose")
    {
        return TrackingMode::SetPose;
    }
    if (mode == "command")
    {
        return TrackingMode::Command;
    }

    RCLCPP_WARN(this->get_logger(), "Invalid tracking_mode=%s, fallback to set_pose.",
        tracking_mode_raw.c_str());
    return TrackingMode::SetPose;
}

bool PlanningSimulatorNode::LoadWorldToMapTransform()
{
    // 坐标系换算统一交给 TrackProvider（内部按优先级裁决 start_pose 来源）。
    common::TrackProvider track_provider;
    const auto [ok, error] = track_provider.Load();
    if (!ok)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to load track data: %s", error.c_str());
        return false;
    }

    const common::Transform t = track_provider.GetTransform(common::Frame::Map, common::Frame::World);
    t_world_map_ = tf2::Transform(
        tf2::Quaternion(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w),
        tf2::Vector3(t.translation.x, t.translation.y, t.translation.z));
    has_world_to_map_transform_ = true;

    RCLCPP_INFO(this->get_logger(),
        "Loaded world<-map transform: x=%.3f, y=%.3f, z=%.3f.",
        t.translation.x, t.translation.y, t.translation.z);
    return true;
}

void PlanningSimulatorNode::OnReset()
{
    // 全局 RESET：重读 world->map 变换（TrackA 随机化后 map 原点跟随新车位）。
    if (!LoadWorldToMapTransform())
    {
        RCLCPP_ERROR(this->get_logger(),
            "Failed to reload world<-map transform on reset, keeping previous transform.");
    }
}

void PlanningSimulatorNode::ConvertWorldPoseToMapPose(const geometry_msgs::msg::Pose& world_pose,
    double& x_map, double& y_map, double& yaw_map) const
{
    tf2::Quaternion q_world(
        world_pose.orientation.x,
        world_pose.orientation.y,
        world_pose.orientation.z,
        world_pose.orientation.w);
    tf2::Transform t_world_vehicle(
        q_world,
        tf2::Vector3(world_pose.position.x, world_pose.position.y, world_pose.position.z));
    const tf2::Transform t_map_vehicle = t_world_map_.inverse() * t_world_vehicle;

    x_map = t_map_vehicle.getOrigin().x();
    y_map = t_map_vehicle.getOrigin().y();

    double roll_map = 0.0;
    double pitch_map = 0.0;
    tf2::Matrix3x3(t_map_vehicle.getRotation()).getRPY(roll_map, pitch_map, yaw_map);
    (void)roll_map;
    (void)pitch_map;
}

geometry_msgs::msg::Pose PlanningSimulatorNode::ConvertMapPoseToWorldPose(
    double x_map, double y_map, double yaw_map) const
{
    tf2::Quaternion q_map;
    q_map.setRPY(0.0, 0.0, yaw_map);
    const tf2::Transform t_map_target(q_map, tf2::Vector3(x_map, y_map, 0.0));
    const tf2::Transform t_world_target = t_world_map_ * t_map_target;

    geometry_msgs::msg::Pose world_pose;
    world_pose.position.x = t_world_target.getOrigin().x();
    world_pose.position.y = t_world_target.getOrigin().y();
    world_pose.position.z = t_world_target.getOrigin().z();

    const tf2::Quaternion& q_world = t_world_target.getRotation();
    world_pose.orientation.x = q_world.x();
    world_pose.orientation.y = q_world.y();
    world_pose.orientation.z = q_world.z();
    world_pose.orientation.w = q_world.w();
    return world_pose;
}

std::size_t PlanningSimulatorNode::FindNearestWaypointIndex(double x_map, double y_map) const
{
    std::size_t nearest_index = 0;
    double min_distance_sq = std::numeric_limits<double>::max();

    for (std::size_t i = 0; i < target_waypoints_.size(); ++i)
    {
        const double dx = target_waypoints_[i].x - x_map;
        const double dy = target_waypoints_[i].y - y_map;
        const double distance_sq = dx * dx + dy * dy;
        if (distance_sq < min_distance_sq)
        {
            min_distance_sq = distance_sq;
            nearest_index = i;
        }
    }

    return nearest_index;
}

bool PlanningSimulatorNode::FindLookaheadTarget(double x_map, double y_map, double yaw_map,
    std::size_t& target_index) const
{
    if (target_waypoints_.empty())
    {
        return false;
    }

    const std::size_t nearest = FindNearestWaypointIndex(x_map, y_map);
    const double lookahead = motion_config_.follower.lookahead_distance_m;

    // 从最近点沿路径向前累计弧长，直到累计 >= lookahead 或到达窗口末尾。
    // 相比旧实现的"全窗口最近点"，保证目标点位于车行进方向前方。
    double accumulated = 0.0;
    std::size_t index = nearest;
    for (std::size_t i = nearest; i + 1 < target_waypoints_.size(); ++i)
    {
        const double seg = std::hypot(
            target_waypoints_[i + 1].x - target_waypoints_[i].x,
            target_waypoints_[i + 1].y - target_waypoints_[i].y);
        accumulated += seg;
        index = i + 1;
        if (accumulated >= lookahead)
        {
            break;
        }
    }

    // 目标点须在车前方（沿车头方向的投影为正）；否则视为无可跟踪目标，静默跳过。
    const double dot = (target_waypoints_[index].x - x_map) * std::cos(yaw_map) +
                       (target_waypoints_[index].y - y_map) * std::sin(yaw_map);
    if (dot <= 0.0)
    {
        return false;
    }

    target_index = index;
    return true;
}

void PlanningSimulatorNode::OnFinalWaypoints(const autoware_msgs::msg::Lane::SharedPtr msg)
{
    if (msg->waypoints.empty())
    {
        StopTrajectory();
        // 空路径告警仅在"由非空切换为空"时输出一次，避免偏离赛道时每帧刷屏。
        if (!last_received_empty_)
        {
            RCLCPP_WARN(this->get_logger(), "Received empty /final_waypoints, stop waypoint jumping.");
        }
        last_received_empty_ = true;
        return;
    }
    last_received_empty_ = false;

    std::vector<WaypointTarget> new_targets;
    new_targets.reserve(msg->waypoints.size());

    // /final_waypoints 的点位定义在起始位姿建立的 map 坐标系下。
    // 只取平面位置；朝向由相邻点方向动态计算。曲率取自 pub 节点写入的 position.z。
    for (const auto& waypoint : msg->waypoints)
    {
        WaypointTarget target;
        target.x = waypoint.pose.pose.position.x;
        target.y = waypoint.pose.pose.position.y;
        target.curvature = waypoint.pose.pose.position.z;
        new_targets.push_back(target);
    }

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        target_waypoints_ = std::move(new_targets);
        next_waypoint_index_ = 0;
        has_active_trajectory_ = false;
        waiting_for_start_pose_ = (motion_config_.tracking_mode == TrackingMode::SetPose);
    }

    if (!has_world_to_map_transform_)
    {
        RCLCPP_ERROR(this->get_logger(), "world<-map transform is unavailable, ignore /final_waypoints.");
        return;
    }
}

void PlanningSimulatorNode::OnSimOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        latest_sim_pose_ = msg->pose.pose;
        has_latest_sim_pose_ = true;
    }

    // set_pose 模式：每次 odom 回调沿路径插值推进一步并发布 set_pose。
    if (motion_config_.tracking_mode == TrackingMode::SetPose)
    {
        geometry_msgs::msg::Pose pose_to_publish;
        if (AdvanceSetPoseFromOdom(msg->pose.pose, pose_to_publish))
        {
            PublishPose(pose_to_publish);
        }
    }
}

void PlanningSimulatorNode::OnRacecarState(const std_msgs::msg::String::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    const bool driving = (msg->data == "DRIVING");
    if (driving && !is_driving_)
    {
        RCLCPP_INFO(this->get_logger(), "Vehicle is DRIVING, command mode will now publish /command.");
    }
    is_driving_ = driving;
}

void PlanningSimulatorNode::StopTrajectory()
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    target_waypoints_.clear();
    next_waypoint_index_ = 0;
    has_active_trajectory_ = false;
    waiting_for_start_pose_ = false;
}

bool PlanningSimulatorNode::AdvanceSetPoseFromOdom(const geometry_msgs::msg::Pose& current_pose,
    geometry_msgs::msg::Pose& pose_to_publish)
{
    if (!has_world_to_map_transform_)
    {
        return false;
    }

    std::lock_guard<std::mutex> lock(state_mutex_);
    if (target_waypoints_.empty())
    {
        has_active_trajectory_ = false;
        waiting_for_start_pose_ = false;
        return false;
    }

    if (!has_active_trajectory_)
    {
        double init_x_map = 0.0;
        double init_y_map = 0.0;
        double init_yaw_map = 0.0;
        ConvertWorldPoseToMapPose(current_pose, init_x_map, init_y_map, init_yaw_map);

        next_waypoint_index_ = FindNearestWaypointIndex(init_x_map, init_y_map);
        has_active_trajectory_ = true;
        waiting_for_start_pose_ = false;
    }

    double current_x_map = 0.0;
    double current_y_map = 0.0;
    double current_yaw_map = 0.0;
    ConvertWorldPoseToMapPose(current_pose, current_x_map, current_y_map, current_yaw_map);

    while (has_active_trajectory_ && next_waypoint_index_ < target_waypoints_.size())
    {
        const WaypointTarget& target = target_waypoints_[next_waypoint_index_];
        const double dx = target.x - current_x_map;
        const double dy = target.y - current_y_map;
        if (std::hypot(dx, dy) > kSetPoseReachThreshold)
        {
            break;
        }

        ++next_waypoint_index_;
        if (next_waypoint_index_ >= target_waypoints_.size())
        {
            has_active_trajectory_ = false;
            waiting_for_start_pose_ = false;
            return false;
        }
    }

    if (!has_active_trajectory_ || next_waypoint_index_ >= target_waypoints_.size())
    {
        return false;
    }

    pose_to_publish = InterpolateSetPoseStep(current_pose, target_waypoints_[next_waypoint_index_]);
    current_motion_pose_ = pose_to_publish;
    has_current_motion_pose_ = true;
    return true;
}

geometry_msgs::msg::Pose PlanningSimulatorNode::InterpolateSetPoseStep(
    const geometry_msgs::msg::Pose& current_pose, const WaypointTarget& target_waypoint) const
{
    double current_x_map = 0.0;
    double current_y_map = 0.0;
    double current_yaw_map = 0.0;
    ConvertWorldPoseToMapPose(current_pose, current_x_map, current_y_map, current_yaw_map);

    const double dx = target_waypoint.x - current_x_map;
    const double dy = target_waypoint.y - current_y_map;
    const double distance = std::hypot(dx, dy);
    if (distance <= kSetPoseReachThreshold)
    {
        return ConvertMapPoseToWorldPose(target_waypoint.x, target_waypoint.y, current_yaw_map);
    }

    const double desired_yaw_map = std::atan2(dy, dx);
    const double yaw_delta = NormalizeAngle(desired_yaw_map - current_yaw_map);
    const double yaw_step = std::clamp(
        yaw_delta,
        -motion_config_.set_pose.turn_speed_limit_rad,
        motion_config_.set_pose.turn_speed_limit_rad);
    const double next_yaw_map = current_yaw_map + yaw_step;

    const double forward_step = std::min(distance, motion_config_.set_pose.straight_acceleration_limit_mps2);
    const double step_ratio = forward_step / distance;
    const double next_x_map = current_x_map + dx * step_ratio;
    const double next_y_map = current_y_map + dy * step_ratio;

    return ConvertMapPoseToWorldPose(next_x_map, next_y_map, next_yaw_map);
}

void PlanningSimulatorNode::OnCommandTimer()
{
    if (motion_config_.tracking_mode != TrackingMode::Command)
    {
        return;
    }

    autoware_msgs::msg::Command command;
    bool should_publish = false;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        // 未进入 DRIVING 状态时静默（不发命令、不刷屏），避免命令被插件丢弃。
        if (!is_driving_ || !has_world_to_map_transform_ || !has_latest_sim_pose_ || target_waypoints_.empty())
        {
            return;
        }

        double current_x_map = 0.0;
        double current_y_map = 0.0;
        double current_yaw_map = 0.0;
        ConvertWorldPoseToMapPose(latest_sim_pose_, current_x_map, current_y_map, current_yaw_map);

        std::size_t target_index = 0;
        if (!FindLookaheadTarget(current_x_map, current_y_map, current_yaw_map, target_index))
        {
            return;
        }

        const WaypointTarget& target = target_waypoints_[target_index];
        const double dx = target.x - current_x_map;
        const double dy = target.y - current_y_map;
        const double heading_error = NormalizeAngle(std::atan2(dy, dx) - current_yaw_map);

        // 速度：基础速度按目标点曲率缩放（曲率来自 pub 节点写入的 position.z）。
        const double curvature = std::max(0.0, target.curvature);
        double speed = motion_config_.follower.base_speed_mps *
            (1.0 - motion_config_.follower.curvature_speed_gain * curvature);
        speed = std::clamp(speed,
            motion_config_.follower.min_speed_mps,
            motion_config_.follower.max_speed_mps);

        command.speed = speed;
        // 转向角（度）：sim 端按度->弧度转为前轮转向角。
        command.angle = heading_error * kRadToDeg;
        command.dv_state = 0;
        should_publish = true;
    }

    if (should_publish)
    {
        PublishCommand(command);
    }
}

void PlanningSimulatorNode::PublishPose(const geometry_msgs::msg::Pose &pose)
{
    pose_pub_->publish(pose);
}

void PlanningSimulatorNode::PublishCommand(const autoware_msgs::msg::Command &command)
{
    command_pub_->publish(command);
}

} // namespace hps
