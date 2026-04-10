#include "hps_core/racecar/CurrentPosePubNode.h"

#include <cstdlib>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <yaml-cpp/yaml.h>

namespace hps
{

AlgoSimBridgeNode::AlgoSimBridgeNode() : Node("algo_sim_bridge_node")
{
    RCLCPP_INFO(this->get_logger(), "AlgoSimBridgeNode has been started.");
    
    SimToMapTransform(); // 从配置文件读取仿真坐标系到地图坐标系的变换

    current_pose_publisher_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/current_pose", 10);
    current_pose_subscription_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/sim/current_pose", 10,
        std::bind(&AlgoSimBridgeNode::OnCurrentPose, this, std::placeholders::_1));
}

void AlgoSimBridgeNode::OnCurrentPose(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    geometry_msgs::msg::PoseStamped poseStamped;
    poseStamped.header.stamp = msg->header.stamp;
    poseStamped.header.frame_id = "map";

    // Gazebo/sim 坐标系下的当前车体位姿
    tf2::Transform T_sim_current;

    tf2::Quaternion q_odom(
        msg->pose.pose.orientation.x,
        msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z,
        msg->pose.pose.orientation.w
    );

    tf2::Vector3 t_odom(
        msg->pose.pose.position.x,
        msg->pose.pose.position.y,
        msg->pose.pose.position.z
    );

    T_sim_current.setOrigin(t_odom);
    T_sim_current.setRotation(q_odom);

    // 先变到“起点车体视角”下（标准车体轴：x 前、y 左、z 上）
    tf2::Transform T_start_relative = this->T_start_.inverse() * T_sim_current;

    // map 坐标约定：x 前、y 左、z 上
    poseStamped.pose.position.x = T_start_relative.getOrigin().x();
    poseStamped.pose.position.y = T_start_relative.getOrigin().y();
    poseStamped.pose.position.z = T_start_relative.getOrigin().z();

    poseStamped.pose.orientation.x = T_start_relative.getRotation().x();
    poseStamped.pose.orientation.y = T_start_relative.getRotation().y();
    poseStamped.pose.orientation.z = T_start_relative.getRotation().z();
    poseStamped.pose.orientation.w = T_start_relative.getRotation().w();

    current_pose_publisher_->publish(poseStamped);
}

void AlgoSimBridgeNode::SimToMapTransform()
{
    const char* configDirEnv = std::getenv("HPS_CONFIG_DIR");
    if (configDirEnv == nullptr)
    {
        RCLCPP_ERROR(this->get_logger(), "HPS_CONFIG_DIR is not set, fallback to identity start transform.");
        this->T_start_.setIdentity();
        return;
    }

    std::string configPath = std::string(configDirEnv) + "/launch.yaml";
    
    YAML::Node config = YAML::LoadFile(configPath);
    
    double x = config["track"]["start_pose"]["x"].as<double>();
    double y = config["track"]["start_pose"]["y"].as<double>();
    double z = config["track"]["start_pose"]["z"].as<double>();
    
    double roll  = config["track"]["start_pose"]["roll"].as<double>();
    double pitch = config["track"]["start_pose"]["pitch"].as<double>();
    double yaw   = config["track"]["start_pose"]["yaw"].as<double>();

    // 临时方案：先使用固定变量控制绕 z 轴 90 度旋转 n 次
    const int rotate_z_90_n = 0;
    const double kHalfPi = 1.5707963267948966;
    yaw += static_cast<double>(rotate_z_90_n) * kHalfPi;
    
    tf2::Quaternion q;
    q.setRPY(roll, pitch, yaw);
    
    tf2::Vector3 t(x, y, z);

    this->T_start_ = tf2::Transform(q, t);

    RCLCPP_INFO(this->get_logger(), "SimToMapTransform: rotate_z_90_n=%d, final_yaw=%.6f", rotate_z_90_n, yaw);
}

} // namespace hps