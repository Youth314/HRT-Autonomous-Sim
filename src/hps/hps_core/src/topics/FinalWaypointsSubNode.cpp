#include "hps_core/topics/FinalWaypointsSubNode.h"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

namespace hps
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

double NormalizeAngle(double angle)
{
    while (angle > kPi)
    {
        angle -= 2.0 * kPi;
    }
    while (angle < -kPi)
    {
        angle += 2.0 * kPi;
    }
    return angle;
}

geometry_msgs::msg::Quaternion BuildQuaternion(double roll, double pitch, double yaw)
{
    tf2::Quaternion q;
    q.setRPY(roll, pitch, yaw);
    q.normalize();

    geometry_msgs::msg::Quaternion quat_msg;
    quat_msg.x = q.x();
    quat_msg.y = q.y();
    quat_msg.z = q.z();
    quat_msg.w = q.w();
    return quat_msg;
}

void ExtractRPY(const geometry_msgs::msg::Quaternion& quat_msg,
    double& roll, double& pitch, double& yaw)
{
    tf2::Quaternion q(quat_msg.x, quat_msg.y, quat_msg.z, quat_msg.w);
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
}

double ExtractYaw(const geometry_msgs::msg::Quaternion& quat_msg)
{
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    ExtractRPY(quat_msg, roll, pitch, yaw);
    return yaw;
}

} // namespace

FinalWaypointsSubNode::FinalWaypointsSubNode() : Node("final_waypoints_sub_node")
{
    RCLCPP_INFO(this->get_logger(), "FinalWaypointsSubNode has been started.");

    if (!LoadMotionConfig())
    {
        RCLCPP_WARN(this->get_logger(),
            "Failed to load final_waypoints_sub motion config, use built-in defaults.");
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

    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / motion_config_.publish_rate_hz));
    motion_timer_ = this->create_wall_timer(period, std::bind(&FinalWaypointsSubNode::OnMotionTimer, this));

    RCLCPP_INFO(this->get_logger(),
        "Using publish_rate=%.2f Hz, linear_speed=%.2f m/s, angular_speed=%.2f rad/s.",
        motion_config_.publish_rate_hz,
        motion_config_.linear_speed_mps,
        motion_config_.angular_speed_radps);
}

std::string FinalWaypointsSubNode::GetMotionConfigPath() const
{
    return ament_index_cpp::get_package_share_directory("hps_core") + "/config/final_waypoints_sub.yaml";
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
        motion_config_.publish_rate_hz = motion["publish_rate_hz"].as<double>();
        motion_config_.linear_speed_mps = motion["linear_speed_mps"].as<double>();
        motion_config_.angular_speed_radps = motion["angular_speed_radps"].as<double>();
        motion_config_.waypoint_position_tolerance_m =
            motion["waypoint_position_tolerance_m"].as<double>();
        motion_config_.waypoint_yaw_tolerance_rad =
            motion["waypoint_yaw_tolerance_rad"].as<double>();
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to parse %s: %s", config_path.c_str(), e.what());
        return false;
    }

    if (motion_config_.publish_rate_hz <= 0.0)
    {
        RCLCPP_WARN(this->get_logger(), "Invalid publish_rate_hz=%.3f, fallback to 20.0 Hz.",
            motion_config_.publish_rate_hz);
        motion_config_.publish_rate_hz = 20.0;
    }
    if (motion_config_.linear_speed_mps <= 0.0)
    {
        RCLCPP_WARN(this->get_logger(), "Invalid linear_speed_mps=%.3f, fallback to 1.0 m/s.",
            motion_config_.linear_speed_mps);
        motion_config_.linear_speed_mps = 1.0;
    }
    if (motion_config_.angular_speed_radps <= 0.0)
    {
        RCLCPP_WARN(this->get_logger(), "Invalid angular_speed_radps=%.3f, fallback to 1.5 rad/s.",
            motion_config_.angular_speed_radps);
        motion_config_.angular_speed_radps = 1.5;
    }
    if (motion_config_.waypoint_position_tolerance_m < 0.0)
    {
        RCLCPP_WARN(this->get_logger(),
            "Invalid waypoint_position_tolerance_m=%.3f, fallback to 0.05 m.",
            motion_config_.waypoint_position_tolerance_m);
        motion_config_.waypoint_position_tolerance_m = 0.05;
    }
    if (motion_config_.waypoint_yaw_tolerance_rad < 0.0)
    {
        RCLCPP_WARN(this->get_logger(),
            "Invalid waypoint_yaw_tolerance_rad=%.3f, fallback to 0.03 rad.",
            motion_config_.waypoint_yaw_tolerance_rad);
        motion_config_.waypoint_yaw_tolerance_rad = 0.03;
    }

    RCLCPP_INFO(this->get_logger(), "Loaded motion config from %s", config_path.c_str());
    return true;
}

void FinalWaypointsSubNode::OnFinalWaypoints(const autoware_msgs::msg::Lane::SharedPtr msg)
{
    if (msg->waypoints.empty())
    {
        StopTrajectory();
        RCLCPP_WARN(this->get_logger(), "Received empty /final_waypoints, stop incremental motion.");
        return;
    }

    std::vector<WaypointTarget> new_targets;
    new_targets.reserve(msg->waypoints.size());

    // /final_waypoints 为项目内约定格式：
    // position.x/y 是平面坐标，orientation.z 记录航向角（rad），position.z 不是车辆高度。
    for (const auto& waypoint : msg->waypoints)
    {
        WaypointTarget target;
        target.x = waypoint.pose.pose.position.x;
        target.y = waypoint.pose.pose.position.y;
        target.yaw = NormalizeAngle(waypoint.pose.pose.orientation.z);
        new_targets.push_back(target);
    }

    geometry_msgs::msg::Pose start_pose;
    bool has_start_pose = false;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        target_waypoints_ = std::move(new_targets);
        current_waypoint_index_ = 0;
        has_active_trajectory_ = false;
        waiting_for_start_pose_ = false;

        if (has_latest_sim_pose_)
        {
            start_pose = latest_sim_pose_;
            has_start_pose = true;
        }
        else if (has_current_motion_pose_)
        {
            start_pose = current_motion_pose_;
            has_start_pose = true;
        }
        else
        {
            waiting_for_start_pose_ = true;
        }
    }

    RCLCPP_INFO(this->get_logger(), "Received /final_waypoints with %zu points.", msg->waypoints.size());

    if (!has_start_pose)
    {
        RCLCPP_WARN(this->get_logger(),
            "No /sim/odom pose available yet, wait for odom before starting incremental motion.");
        return;
    }

    StartTrajectoryFromPose(start_pose);
}

void FinalWaypointsSubNode::OnSimOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    bool should_start = false;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        latest_sim_pose_ = msg->pose.pose;
        has_latest_sim_pose_ = true;
        should_start = waiting_for_start_pose_ && !target_waypoints_.empty();
    }

    if (!should_start)
    {
        return;
    }

    if (StartTrajectoryFromPose(msg->pose.pose))
    {
        RCLCPP_INFO(this->get_logger(), "Start incremental motion after receiving the first /sim/odom pose.");
    }
}

bool FinalWaypointsSubNode::StartTrajectoryFromPose(const geometry_msgs::msg::Pose& start_pose)
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (target_waypoints_.empty())
    {
        return false;
    }

    current_motion_pose_ = start_pose;
    has_current_motion_pose_ = true;
    current_waypoint_index_ = 0;
    waiting_for_start_pose_ = false;
    has_active_trajectory_ = true;

    double start_yaw = 0.0;
    ExtractRPY(start_pose.orientation, fixed_roll_, fixed_pitch_, start_yaw);
    fixed_z_ = start_pose.position.z;

    current_motion_pose_.position.z = fixed_z_;
    current_motion_pose_.orientation = BuildQuaternion(fixed_roll_, fixed_pitch_, NormalizeAngle(start_yaw));
    return true;
}

void FinalWaypointsSubNode::StopTrajectory()
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    target_waypoints_.clear();
    current_waypoint_index_ = 0;
    has_active_trajectory_ = false;
    waiting_for_start_pose_ = false;
}

void FinalWaypointsSubNode::OnMotionTimer()
{
    geometry_msgs::msg::Pose pose_to_publish;
    bool should_publish = false;
    bool trajectory_completed = false;

    const double dt = 1.0 / motion_config_.publish_rate_hz;
    const double max_linear_step = motion_config_.linear_speed_mps * dt;
    const double max_yaw_step = motion_config_.angular_speed_radps * dt;

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!has_active_trajectory_ || current_waypoint_index_ >= target_waypoints_.size())
        {
            return;
        }

        while (current_waypoint_index_ < target_waypoints_.size())
        {
            const WaypointTarget& target = target_waypoints_[current_waypoint_index_];

            const double dx = target.x - current_motion_pose_.position.x;
            const double dy = target.y - current_motion_pose_.position.y;
            const double distance = std::hypot(dx, dy);

            const double current_yaw = ExtractYaw(current_motion_pose_.orientation);
            const double yaw_error = NormalizeAngle(target.yaw - current_yaw);

            const bool position_reached =
                distance <= motion_config_.waypoint_position_tolerance_m;
            const bool yaw_reached =
                std::abs(yaw_error) <= motion_config_.waypoint_yaw_tolerance_rad;

            if (position_reached && yaw_reached)
            {
                current_motion_pose_.position.x = target.x;
                current_motion_pose_.position.y = target.y;
                current_motion_pose_.position.z = fixed_z_;
                current_motion_pose_.orientation = BuildQuaternion(fixed_roll_, fixed_pitch_, target.yaw);
                pose_to_publish = current_motion_pose_;
                should_publish = true;

                ++current_waypoint_index_;
                if (current_waypoint_index_ >= target_waypoints_.size())
                {
                    has_active_trajectory_ = false;
                    trajectory_completed = true;
                    break;
                }
                continue;
            }

            double next_x = current_motion_pose_.position.x;
            double next_y = current_motion_pose_.position.y;
            if (distance > 1e-9)
            {
                const double linear_step = std::min(max_linear_step, distance);
                next_x += dx / distance * linear_step;
                next_y += dy / distance * linear_step;
                if (distance <= max_linear_step)
                {
                    next_x = target.x;
                    next_y = target.y;
                }
            }
            else
            {
                next_x = target.x;
                next_y = target.y;
            }

            double next_yaw = current_yaw;
            if (std::abs(yaw_error) > 1e-9)
            {
                const double yaw_step = std::min(max_yaw_step, std::abs(yaw_error));
                next_yaw = NormalizeAngle(current_yaw + std::copysign(yaw_step, yaw_error));
                if (std::abs(yaw_error) <= max_yaw_step)
                {
                    next_yaw = target.yaw;
                }
            }
            else
            {
                next_yaw = target.yaw;
            }

            current_motion_pose_.position.x = next_x;
            current_motion_pose_.position.y = next_y;
            current_motion_pose_.position.z = fixed_z_;
            current_motion_pose_.orientation = BuildQuaternion(fixed_roll_, fixed_pitch_, next_yaw);

            pose_to_publish = current_motion_pose_;
            should_publish = true;
            break;
        }
    }

    if (should_publish)
    {
        PublishPose(pose_to_publish);
    }

    if (trajectory_completed)
    {
        RCLCPP_INFO(this->get_logger(), "Completed incremental motion through all /final_waypoints.");
    }
}

void FinalWaypointsSubNode::PublishPose(const geometry_msgs::msg::Pose &pose)
{
    pose_pub_->publish(pose);
}

} // namespace hps
