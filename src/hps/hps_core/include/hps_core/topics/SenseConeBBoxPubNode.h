#pragma once

#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_msgs/msg/tf_message.hpp"
#include "vision_msgs/msg/detection3_d_array.hpp"
 
#include <tf2/LinearMath/Transform.h>

namespace hps
{

class SenseConeBBoxPubNode : public rclcpp::Node
{
public:
    SenseConeBBoxPubNode();

private:
    struct ConeInfo
    {
        std::string name;
        std::string color;
        std::string size;
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
        double yaw = 0.0;
    };
    struct LidarConfig
    {
        double mount_x = 0.0;
        double mount_y = 0.0;
        double mount_z = 0.0;
        double mount_yaw = 0.0;
        double range_min = 0.0;
        double range_max = 40.0;
        double fov_deg = 120.0;
    };

    // 从 HPS_CONFIG_DIR/launch.yaml 读取赛道名，并加载安装目录中的 tracks/<track>.json
    bool LoadTrackCones();
    // 从 hps_core/config/sense_cone_bbox.yaml 加载激光雷达与发布时间戳配置
    bool LoadNodeConfig();
    // 缓存激光雷达时间戳，仅在时间戳来源配置为 lidar 时用于 /sense_cone_bbox 的消息时间
    void OnLidarPoints(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    // 订阅 /tf_static，提取 world->map 变换
    void OnTfStatic(const tf2_msgs::msg::TFMessage::SharedPtr msg);
    // 订阅 /sim/odom，获取车辆在 world 下位姿
    void OnSimOdom(const nav_msgs::msg::Odometry::SharedPtr msg);

    bool IsConeVisibleInLidar(const tf2::Vector3& cone_in_map, const tf2::Transform& t_map_lidar) const;
    std::string ResolveClassIdFromColor(const std::string& cone_color) const;

    int publish_rate_hz_ = 10; // 发布 /sense_cone_bbox 的频率
    std::string publish_mode_ = "Timer"; // 发布模式（当前仅支持 Timer）
    std::string timestamp_source_ = "System"; // 发布时间戳来源（System/Lidar）

    void PublishSenseConeBBox();

    std::vector<ConeInfo> cones_;
    LidarConfig lidar_config_;
    bool has_lidar_stamp_ = false;
    rclcpp::Time latest_lidar_stamp_;
    bool has_world_to_map_tf_ = false;
    bool has_world_to_vehicle_pose_ = false;

    // tf 中的 world->map，与 /sim/odom 中的 world->vehicle 组合用于计算 map->lidar 位姿
    tf2::Transform t_world_map_;
    tf2::Transform t_world_vehicle_;

    rclcpp::TimerBase::SharedPtr publish_timer_;
    rclcpp::Publisher<vision_msgs::msg::Detection3DArray>::SharedPtr sense_cone_bbox_pub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_points_sub_;
    rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sim_odom_sub_;
};

} // namespace hps
