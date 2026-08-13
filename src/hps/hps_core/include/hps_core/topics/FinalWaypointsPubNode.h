#pragma once

#include <cstddef>
#include <mutex>
#include <string>
#include <vector>

#include <autoware_msgs/msg/lane.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include "hps_core/common/ManagedNode.hpp"
#include "hps_core/common/TrackProvider.hpp"
#include "hps_core/common/DelayConfig.hpp"
#include "hps_core/common/DelayedPublisher.hpp"

namespace hps
{

// 发布 /final_waypoints：赛道中线（track.json 唯一信源）滚动窗口的仿真规划替代。
// 语义镜像 pathplanninga 的 SendPath（src/pathplanninga/src/PlanningBasic.cpp）：
// 以当前车辆位姿为基准，取车头方向角度锥内的最近中线点，发布前方一组路径点，
// 闭环赛道回绕形成连续多圈。点位定义在 map 坐标系（下游 PlanningSimulatorNode 约定）。
class FinalWaypointsPubNode : public common::ManagedNode
{
public:
    FinalWaypointsPubNode();
    ~FinalWaypointsPubNode() override = default;

private:
    // 滚动窗口参数（config/final_waypoints_pub.yaml）。
    struct WindowConfig
    {
        double spacing_m = 1.0;              // 中线等弧长采样间距（m）
        std::size_t send_point_num = 30;     // 每次发布的路径点数（对齐 SendPointSize）
        double off_track_distance_m = 5.0;   // 最近点超过该距离视为偏离赛道，发空 Lane
        double max_visible_distance_m = 20.0; // 车辆前方 waypoint 最远可见距离（m）
        double visible_fov_deg = 120.0;       // 车辆前方 waypoint 可视角（度）
    };

    bool LoadConfig();
    bool LoadCenterline();
    bool LoadDelayConfig(int publish_rate_hz); // 读取输出延迟配置（final_waypoints_pub.yaml 的 delay 段）

    // 全局 RESET：重读 TrackProvider 并重采样 map 系中线。
    void OnReset() override;
    // 闭环回绕 / 开环夹取的采样点访问（index 可为负）。
    common::Vec3 PointAt(std::ptrdiff_t index) const;

    void OnSimOdom(const nav_msgs::msg::Odometry::SharedPtr msg);
    void OnPublishTimer();
    bool BuildWindow(const common::Vec3& car_map, double car_yaw_map, autoware_msgs::msg::Lane& out);
    void PublishFinalWaypoints(const autoware_msgs::msg::Lane& msg, const rclcpp::Time& ref_stamp);

    WindowConfig window_config_;
    common::TrackProvider track_;
    std::vector<common::CenterLinePoint> centerline_; // map 系等弧长采样点
    bool centerline_closed_ = false;
    std::vector<double> heading_map_;        // 每点切向航向（map 系，启动时预计算）
    std::vector<double> curvature_smoothed_; // 每点平滑曲率（镜像 pathplanninga，预计算）

    std::mutex odom_mutex_;
    geometry_msgs::msg::Pose latest_sim_pose_;
    bool has_latest_sim_pose_ = false;
    rclcpp::Time latest_sim_stamp_;
    bool has_latest_sim_stamp_ = false;

    // 输出延迟（final_waypoints_pub.yaml 的 delay 段；delay>0 时 header 用 odom sim 戳）
    common::DelayConfig delay_cfg_;
    common::DelayedPublisher<autoware_msgs::msg::Lane> delay_pub_;

    // 滚动窗口起点（每周期锚定到可视范围内、行驶方向一致的最近点）。
    std::size_t window_start_index_ = 0;

    rclcpp::Publisher<autoware_msgs::msg::Lane>::SharedPtr final_waypoints_pub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sim_odom_sub_;
    rclcpp::TimerBase::SharedPtr publish_timer_;
};

} // namespace hps
