#pragma once

#include <string>
#include <mutex>
#include <unordered_set>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <lidar_msgs/msg/lidar_output.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2/LinearMath/Transform.h>

namespace hps
{

class LidarOutputPubNode : public rclcpp::Node
{
public:
    LidarOutputPubNode();
    ~LidarOutputPubNode() override = default;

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

    struct IncrementalCone
    {
        // 以赛道真值中的 name 作为“首次入图”去重键。
        std::string cone_name;
        int label = 100;
        // 该目标在 /lidar_output 中的唯一 value 编号（首次入图分配，后续保持不变）。
        double unique_value = 0.0;
        // 保存在 map 坐标系下，发布时直接写入 global_bounding_box_array。
        tf2::Vector3 position_map = tf2::Vector3(0.0, 0.0, 0.0);
        tf2::Quaternion orientation_map = tf2::Quaternion(0.0, 0.0, 0.0, 1.0);
    };

    bool LoadTrackCones();
    bool LoadLidarConfig();
    void OnSimOdom(const nav_msgs::msg::Odometry::SharedPtr msg);
    void OnTfStatic(const tf2_msgs::msg::TFMessage::SharedPtr msg);
    void OnRacecarEvent(const std_msgs::msg::String::SharedPtr msg);
    bool IsConeVisibleInLidar(const tf2::Vector3& cone_in_map, const tf2::Transform& t_lidar_map) const;
    int ResolveLabelFromColor(const std::string& cone_color) const;
    tf2::Quaternion ResolveConeOrientationInMap(double cone_yaw) const;
    // 增量建图策略：首次看到就入图，后续重复看到不再更新（不做融合）。
    void UpdateIncrementalMap(const std::string& cone_name, int label,
        const tf2::Vector3& position_map, const tf2::Quaternion& orientation_map);
    int lidar_output_pub_rate_ = 10; // 发布频率，单位Hz
    std::string publish_mode_ = "Timer"; // 发布模式参数（当前仅支持 Timer）
    mutable std::mutex state_mutex_;
    bool has_world_to_map_tf_ = false;
    bool has_world_to_vehicle_pose_ = false;
    bool has_odom_stamp_ = false;
    rclcpp::Time latest_odom_stamp_;
    tf2::Transform t_world_map_;
    tf2::Transform t_world_vehicle_;
    std::vector<ConeInfo> cones_;
    LidarConfig lidar_config_;
    double range_min_sq_ = 0.0;
    double range_max_sq_ = 40.0 * 40.0;
    double tan_half_fov_ = 0.0;
    std::vector<IncrementalCone> incremental_cones_;
    std::unordered_set<std::string> incremental_cone_names_;
    double next_unique_value_ = 1.0;
    rclcpp::TimerBase::SharedPtr publish_timer_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sim_odom_sub_;
    rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr racecar_event_sub_;
    void PublishLidarOutput();
    rclcpp::Publisher<lidar_msgs::msg::LidarOutput>::SharedPtr lidar_output_pub_;
};

} // namespace hps
