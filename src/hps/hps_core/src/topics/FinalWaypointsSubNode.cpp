#include "hps_core/topics/FinalWaypointsSubNode.h"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdlib>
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

FinalWaypointsSubNode::FinalWaypointsSubNode() : Node("final_waypoints_sub_node")
{
    RCLCPP_INFO(this->get_logger(), "FinalWaypointsSubNode has been started.");
    t_world_map_.setIdentity();

    if (!LoadMotionConfig())
    {
        RCLCPP_WARN(this->get_logger(),
            "Failed to load final_waypoints_sub motion config, use built-in defaults.");
    }
    if (!LoadWorldToMapTransform())
    {
        RCLCPP_ERROR(this->get_logger(),
            "Failed to load world<-map transform from launch.yaml, waypoint tracking will stay disabled.");
    }

    // 定义订阅器，订阅final_waypoints话题
    final_waypoints_sub_ = this->create_subscription<autoware_msgs::msg::Lane>(
        "/final_waypoints", 10,
        std::bind(&FinalWaypointsSubNode::OnFinalWaypoints, this, std::placeholders::_1));

    // 订阅仿真 odom，用当前车辆位姿作为轨迹插值起点。
    sim_odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/sim/odom", 10,
        std::bind(&FinalWaypointsSubNode::OnSimOdom, this, std::placeholders::_1));

    // 发布 /core/set_pose，Gazebo 插件会将车辆加载到该位姿。
    pose_pub_ = this->create_publisher<geometry_msgs::msg::Pose>("/core/set_pose", 10);

    // Command 模式下发布给 CommandSubNode，再由其转换到 /algo/cmd。
    command_pub_ = this->create_publisher<autoware_msgs::msg::Command>("/command", 10);

    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(motion_config_.move_interval_s));
    motion_timer_ = this->create_wall_timer(period, std::bind(&FinalWaypointsSubNode::OnMotionTimer, this));

    RCLCPP_INFO(this->get_logger(),
        "Using tracking_mode=%s, move_interval=%.2f s.",
        TrackingModeToString(motion_config_.tracking_mode).c_str(),
        motion_config_.move_interval_s);
}

std::string FinalWaypointsSubNode::GetMotionConfigPath() const
{
    return ament_index_cpp::get_package_share_directory("hps_core") + "/config/final_waypoints_sub.yaml";
}

std::string FinalWaypointsSubNode::GetLaunchConfigPath() const
{
    const char* config_dir_env = std::getenv("HPS_CONFIG_DIR");
    if (config_dir_env == nullptr)
    {
        return "";
    }

    return std::string(config_dir_env) + "/launch.yaml";
}

bool FinalWaypointsSubNode::LoadMotionConfig()
{
    const std::string config_path = GetMotionConfigPath();
    YAML::Node config;
    try
    {
        config = YAML::LoadFile(config_path);
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to load %s: %s", config_path.c_str(), e.what());
        return false;
    }

    if (!config["motion"])
    {
        RCLCPP_ERROR(this->get_logger(), "%s missing key: motion", config_path.c_str());
        return false;
    }

    try
    {
        const YAML::Node motion = config["motion"];
        motion_config_.tracking_mode = ParseTrackingMode(motion["tracking_mode"].as<std::string>());
        motion_config_.move_interval_s = motion["move_interval_s"].as<double>();
        motion_config_.command_min_target_distance_m =
            motion["command_min_target_distance_m"].as<double>();
        if (motion["set_pose_turn_speed_limit_rad"])
        {
            motion_config_.set_pose_turn_speed_limit_rad =
                motion["set_pose_turn_speed_limit_rad"].as<double>();
        }
        if (motion["set_pose_straight_acceleration_limit_mps2"])
        {
            motion_config_.set_pose_straight_acceleration_limit_mps2 =
                motion["set_pose_straight_acceleration_limit_mps2"].as<double>();
        }
        if (motion["command_min_speed_mps"])
        {
            motion_config_.command_min_speed_mps =
                motion["command_min_speed_mps"].as<double>();
        }
        if (motion["command_max_speed_mps"])
        {
            motion_config_.command_max_speed_mps =
                motion["command_max_speed_mps"].as<double>();
        }
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to parse %s: %s", config_path.c_str(), e.what());
        return false;
    }

    if (motion_config_.move_interval_s <= 0.0)
    {
        RCLCPP_WARN(this->get_logger(), "Invalid move_interval_s=%.3f, fallback to 0.5 s.",
            motion_config_.move_interval_s);
        motion_config_.move_interval_s = 0.5;
    }
    if (motion_config_.command_min_target_distance_m < 0.0)
    {
        RCLCPP_WARN(this->get_logger(),
            "Invalid command_min_target_distance_m=%.3f, fallback to 1.0 m.",
            motion_config_.command_min_target_distance_m);
        motion_config_.command_min_target_distance_m = 1.0;
    }
    if (motion_config_.command_min_speed_mps < 0.0)
    {
        RCLCPP_WARN(this->get_logger(),
            "Invalid command_min_speed_mps=%.3f, fallback to 0.0 m/s.",
            motion_config_.command_min_speed_mps);
        motion_config_.command_min_speed_mps = 0.0;
    }
    if (motion_config_.command_max_speed_mps < 0.0)
    {
        RCLCPP_WARN(this->get_logger(),
            "Invalid command_max_speed_mps=%.3f, fallback to 10.0 m/s.",
            motion_config_.command_max_speed_mps);
        motion_config_.command_max_speed_mps = 10.0;
    }
    if (motion_config_.command_min_speed_mps > motion_config_.command_max_speed_mps)
    {
        RCLCPP_WARN(this->get_logger(),
            "command_min_speed_mps=%.3f is greater than command_max_speed_mps=%.3f, clamp min speed to max speed.",
            motion_config_.command_min_speed_mps,
            motion_config_.command_max_speed_mps);
        motion_config_.command_min_speed_mps = motion_config_.command_max_speed_mps;
    }
    if (motion_config_.set_pose_turn_speed_limit_rad < 0.0)
    {
        RCLCPP_WARN(this->get_logger(),
            "Invalid set_pose_turn_speed_limit_rad=%.3f, fallback to 0.15 rad.",
            motion_config_.set_pose_turn_speed_limit_rad);
        motion_config_.set_pose_turn_speed_limit_rad = 0.15;
    }
    if (motion_config_.set_pose_straight_acceleration_limit_mps2 < 0.0)
    {
        RCLCPP_WARN(this->get_logger(),
            "Invalid set_pose_straight_acceleration_limit_mps2=%.3f, fallback to 0.15 m.",
            motion_config_.set_pose_straight_acceleration_limit_mps2);
        motion_config_.set_pose_straight_acceleration_limit_mps2 = 0.15;
    }

    RCLCPP_INFO(this->get_logger(), "Loaded motion config from %s", config_path.c_str());
    return true;
}

std::string FinalWaypointsSubNode::TrackingModeToString(TrackingMode mode) const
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

FinalWaypointsSubNode::TrackingMode FinalWaypointsSubNode::ParseTrackingMode(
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

bool FinalWaypointsSubNode::LoadWorldToMapTransform()
{
    const std::string launch_config_path = GetLaunchConfigPath();
    if (launch_config_path.empty())
    {
        RCLCPP_ERROR(this->get_logger(), "HPS_CONFIG_DIR is not set, cannot read launch.yaml.");
        return false;
    }

    YAML::Node launch_config;
    try
    {
        launch_config = YAML::LoadFile(launch_config_path);
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to load %s: %s", launch_config_path.c_str(), e.what());
        return false;
    }

    if (!launch_config["track"] || !launch_config["track"]["start_pose"])
    {
        RCLCPP_ERROR(this->get_logger(), "%s missing key: track.start_pose", launch_config_path.c_str());
        return false;
    }

    try
    {
        const YAML::Node start_pose = launch_config["track"]["start_pose"];
        const double x = start_pose["x"].as<double>();
        const double y = start_pose["y"].as<double>();
        const double z = start_pose["z"].as<double>();
        const double roll = start_pose["roll"].as<double>();
        const double pitch = start_pose["pitch"].as<double>();
        const double yaw = start_pose["yaw"].as<double>();

        tf2::Quaternion q;
        q.setRPY(roll, pitch, yaw);
        t_world_map_ = tf2::Transform(q, tf2::Vector3(x, y, z));
        has_world_to_map_transform_ = true;

        RCLCPP_INFO(this->get_logger(),
            "Loaded track.start_pose from %s: x=%.3f, y=%.3f, z=%.3f, roll=%.3f, pitch=%.3f, yaw=%.3f.",
            launch_config_path.c_str(), x, y, z, roll, pitch, yaw);
        return true;
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to parse track.start_pose from %s: %s",
            launch_config_path.c_str(), e.what());
        return false;
    }
}

void FinalWaypointsSubNode::ConvertWorldPoseToMapPose(const geometry_msgs::msg::Pose& world_pose,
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

geometry_msgs::msg::Pose FinalWaypointsSubNode::ConvertMapPoseToWorldPose(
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

double FinalWaypointsSubNode::ResolveWaypointYawInMap(std::size_t waypoint_index, double fallback_yaw_map) const
{
    if (target_waypoints_.size() <= 1 || waypoint_index >= target_waypoints_.size())
    {
        return fallback_yaw_map;
    }

    double dx = 0.0;
    double dy = 0.0;
    if (waypoint_index + 1 < target_waypoints_.size())
    {
        dx = target_waypoints_[waypoint_index + 1].x - target_waypoints_[waypoint_index].x;
        dy = target_waypoints_[waypoint_index + 1].y - target_waypoints_[waypoint_index].y;
    }
    else
    {
        dx = target_waypoints_[waypoint_index].x - target_waypoints_[waypoint_index - 1].x;
        dy = target_waypoints_[waypoint_index].y - target_waypoints_[waypoint_index - 1].y;
    }

    if (std::hypot(dx, dy) <= 1e-9)
    {
        return fallback_yaw_map;
    }

    return std::atan2(dy, dx);
}

std::size_t FinalWaypointsSubNode::FindNearestWaypointIndex(double x_map, double y_map) const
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

bool FinalWaypointsSubNode::FindNearestWaypointIndexWithMinDistance(double x_map, double y_map,
    double min_distance, std::size_t& nearest_index, double& nearest_distance) const
{
    bool found = false;
    double min_distance_sq = std::numeric_limits<double>::max();
    const double min_allowed_distance_sq = min_distance * min_distance;

    for (std::size_t i = 0; i < target_waypoints_.size(); ++i)
    {
        const double dx = target_waypoints_[i].x - x_map;
        const double dy = target_waypoints_[i].y - y_map;
        const double distance_sq = dx * dx + dy * dy;
        if (distance_sq < min_allowed_distance_sq)
        {
            continue;
        }
        if (distance_sq < min_distance_sq)
        {
            min_distance_sq = distance_sq;
            nearest_index = i;
            found = true;
        }
    }

    if (!found)
    {
        nearest_distance = 0.0;
        return false;
    }

    nearest_distance = std::sqrt(min_distance_sq);
    return true;
}

void FinalWaypointsSubNode::OnFinalWaypoints(const autoware_msgs::msg::Lane::SharedPtr msg)
{
    if (msg->waypoints.empty())
    {
        StopTrajectory();
        RCLCPP_WARN(this->get_logger(), "Received empty /final_waypoints, stop waypoint jumping.");
        return;
    }

    std::vector<WaypointTarget> new_targets;
    new_targets.reserve(msg->waypoints.size());

    // /final_waypoints 的点位定义在起始位姿建立的 map 坐标系下。
    // 这里只取平面位置；朝向改为在跟踪时由相邻点方向动态计算。
    for (const auto& waypoint : msg->waypoints)
    {
        WaypointTarget target;
        target.x = waypoint.pose.pose.position.x;
        target.y = waypoint.pose.pose.position.y;
        new_targets.push_back(target);
    }

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        target_waypoints_ = std::move(new_targets);
        next_waypoint_index_ = 0;
        has_active_trajectory_ = false;
        waiting_for_start_pose_ = (motion_config_.tracking_mode == TrackingMode::SetPose);
    }

    RCLCPP_INFO(this->get_logger(), "Received /final_waypoints with %zu points.", msg->waypoints.size());

    if (!has_world_to_map_transform_)
    {
        RCLCPP_ERROR(this->get_logger(), "world<-map transform is unavailable, ignore /final_waypoints.");
        return;
    }
}

void FinalWaypointsSubNode::OnSimOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        latest_sim_pose_ = msg->pose.pose;
        has_latest_sim_pose_ = true;
    }

    if (motion_config_.tracking_mode == TrackingMode::SetPose)
    {
        geometry_msgs::msg::Pose pose_to_publish;
        if (AdvanceSetPoseFromOdom(msg->pose.pose, pose_to_publish))
        {
            PublishPose(pose_to_publish);
        }
        return;
    }

    bool should_start = false;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        should_start = waiting_for_start_pose_ && !target_waypoints_.empty();
        if (should_start)
        {
            waiting_for_start_pose_ = false;
        }
    }

    if (!should_start)
    {
        return;
    }
}

bool FinalWaypointsSubNode::StartTrajectoryFromPose(
    const geometry_msgs::msg::Pose& start_pose, geometry_msgs::msg::Pose& pose_to_publish)
{
    if (!has_world_to_map_transform_)
    {
        return false;
    }

    std::lock_guard<std::mutex> lock(state_mutex_);
    if (target_waypoints_.empty())
    {
        return false;
    }

    double x_map = 0.0;
    double y_map = 0.0;
    double yaw_map = 0.0;
    ConvertWorldPoseToMapPose(start_pose, x_map, y_map, yaw_map);

    const std::size_t nearest_waypoint_index = FindNearestWaypointIndex(x_map, y_map);
    const double nearest_waypoint_yaw_map = ResolveWaypointYawInMap(nearest_waypoint_index, yaw_map);

    pose_to_publish = ConvertMapPoseToWorldPose(
        target_waypoints_[nearest_waypoint_index].x,
        target_waypoints_[nearest_waypoint_index].y,
        nearest_waypoint_yaw_map);

    current_motion_pose_ = pose_to_publish;
    has_current_motion_pose_ = true;
    last_commanded_yaw_map_ = nearest_waypoint_yaw_map;
    waiting_for_start_pose_ = false;
    next_waypoint_index_ = nearest_waypoint_index + 1;
    has_active_trajectory_ = next_waypoint_index_ < target_waypoints_.size();

    RCLCPP_INFO(this->get_logger(),
        "Nearest waypoint index=%zu selected from current map pose (x=%.3f, y=%.3f).",
        nearest_waypoint_index, x_map, y_map);
    return true;
}

void FinalWaypointsSubNode::StopTrajectory()
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    target_waypoints_.clear();
    next_waypoint_index_ = 0;
    has_active_trajectory_ = false;
    waiting_for_start_pose_ = false;
}

bool FinalWaypointsSubNode::SelectSetPoseTargetFromCurrentPose(const geometry_msgs::msg::Pose& current_pose)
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

    double current_x_map = 0.0;
    double current_y_map = 0.0;
    double current_yaw_map = 0.0;
    ConvertWorldPoseToMapPose(current_pose, current_x_map, current_y_map, current_yaw_map);

    next_waypoint_index_ = FindNearestWaypointIndex(current_x_map, current_y_map);
    has_active_trajectory_ = true;
    waiting_for_start_pose_ = false;
    return true;
}

bool FinalWaypointsSubNode::AdvanceSetPoseFromOdom(const geometry_msgs::msg::Pose& current_pose,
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

geometry_msgs::msg::Pose FinalWaypointsSubNode::InterpolateSetPoseStep(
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
        -motion_config_.set_pose_turn_speed_limit_rad,
        motion_config_.set_pose_turn_speed_limit_rad);
    const double next_yaw_map = current_yaw_map + yaw_step;

    const double forward_step = std::min(distance, motion_config_.set_pose_straight_acceleration_limit_mps2);
    const double step_ratio = forward_step / distance;
    const double next_x_map = current_x_map + dx * step_ratio;
    const double next_y_map = current_y_map + dy * step_ratio;

    return ConvertMapPoseToWorldPose(next_x_map, next_y_map, next_yaw_map);
}

void FinalWaypointsSubNode::OnMotionTimer()
{
    if (motion_config_.tracking_mode == TrackingMode::Command)
    {
        OnCommandTimer();
    }
}

void FinalWaypointsSubNode::OnSetPoseTimer()
{
    geometry_msgs::msg::Pose pose_to_publish;
    bool should_publish = false;
    bool trajectory_completed = false;

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!has_active_trajectory_ || next_waypoint_index_ >= target_waypoints_.size())
        {
            return;
        }

        const std::size_t waypoint_index = next_waypoint_index_;
        const double waypoint_yaw_map = ResolveWaypointYawInMap(waypoint_index, last_commanded_yaw_map_);

        pose_to_publish = ConvertMapPoseToWorldPose(
            target_waypoints_[waypoint_index].x,
            target_waypoints_[waypoint_index].y,
            waypoint_yaw_map);
        current_motion_pose_ = pose_to_publish;
        has_current_motion_pose_ = true;
        last_commanded_yaw_map_ = waypoint_yaw_map;
        ++next_waypoint_index_;
        has_active_trajectory_ = next_waypoint_index_ < target_waypoints_.size();
        trajectory_completed = !has_active_trajectory_;
        should_publish = true;
    }

    if (should_publish)
    {
        PublishPose(pose_to_publish);
    }

    if (trajectory_completed)
    {
        RCLCPP_INFO(this->get_logger(), "Completed sequential waypoint jumping through all /final_waypoints.");
    }
}

void FinalWaypointsSubNode::OnCommandTimer()
{
    autoware_msgs::msg::Command command;
    bool should_publish = false;

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!has_world_to_map_transform_ || !has_latest_sim_pose_ || target_waypoints_.empty())
        {
            return;
        }

        double current_x_map = 0.0;
        double current_y_map = 0.0;
        double current_yaw_map = 0.0;
        ConvertWorldPoseToMapPose(latest_sim_pose_, current_x_map, current_y_map, current_yaw_map);

        std::size_t nearest_waypoint_index = 0;
        double distance = 0.0;
        if (!FindNearestWaypointIndexWithMinDistance(
            current_x_map,
            current_y_map,
            motion_config_.command_min_target_distance_m,
            nearest_waypoint_index,
            distance))
        {
            command.speed = 0.0;
            command.angle = 0.0;
            should_publish = true;
        }
        else
        {
            const WaypointTarget& nearest_waypoint = target_waypoints_[nearest_waypoint_index];
            const double dx = nearest_waypoint.x - current_x_map;
            const double dy = nearest_waypoint.y - current_y_map;

            command.speed = std::clamp(
                distance,
                motion_config_.command_min_speed_mps,
                motion_config_.command_max_speed_mps);
            if (distance > 1e-9)
            {
                const double target_yaw_map = std::atan2(dy, dx);
                command.angle = NormalizeAngle(target_yaw_map - current_yaw_map) * kRadToDeg;
            }
            else
            {
                command.angle = 0.0;
            }

            // dv_state 不参与当前控制逻辑，保持消息默认值。
            should_publish = true;
        }
    }

    if (should_publish)
    {
        PublishCommand(command);
    }
}

void FinalWaypointsSubNode::PublishPose(const geometry_msgs::msg::Pose &pose)
{
    pose_pub_->publish(pose);
}

void FinalWaypointsSubNode::PublishCommand(const autoware_msgs::msg::Command &command)
{
    command_pub_->publish(command);
}

} // namespace hps
