#pragma once

#include <cstdint>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include "has_core/common/ManagedNode.hpp"

#include "has_core/common/MapTypes.hpp"
#include "has_core/common/DelayConfig.hpp"
#include "has_core/common/DelayedPublisher.hpp"
#include "has_core/topics/lidar_output_pub/LidarOutputMapProcessor.h"

#include <lidar_msgs/msg/lidar_output.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2_msgs/msg/tf_message.hpp>

namespace has
{

namespace common
{
class TrackProvider;
} // namespace common

class LidarOutputPubNode : public common::ManagedNode
{
public:
    LidarOutputPubNode();
    ~LidarOutputPubNode() override = default;

private:
    void OnSimOdom(const nav_msgs::msg::Odometry::SharedPtr msg);
    void OnTfStatic(const tf2_msgs::msg::TFMessage::SharedPtr msg);
    void OnRacecarEvent(const std_msgs::msg::String::SharedPtr msg);
    void OnPublishTimer();

    bool LoadInitialMapFromJson(); // 从 JSON 文件加载初始地图
    bool LoadProcessorConfig(); // 主节点使用 yaml-cpp 读取配置并传给 Processor
    bool LoadDelayConfig(); // 读取输出延迟配置（lidar_output_pub.yaml 的 delay 段）
    bool BuildGlobalMapFromTrack(const common::TrackProvider& store); // TrackB：一次性构建带噪声的全局图
    bool ApplyPendingOps(); // 应用所有待处理的增量修改，返回是否有改动
    void RebuildCachedOutput(); // 从 cone_table_ 重建发布缓存，更新 publish_order_ 和 cached_output_msg_
    void RefreshHeaderStamp(); // 仅更新 cached_output_msg_ 的 header.stamp，保持其他内容不变

    int publish_rate_hz_ = 10;
    std::string topic_name_ = "/lidar_output"; // 发布话题名参数

    // 输出延迟（lidar_output_pub.yaml 的 delay 段；仅发布线程访问缓冲，RESET 经标志清除）
    common::DelayConfig delay_cfg_;
    common::DelayedPublisher<lidar_msgs::msg::LidarOutput> delay_pub_;
    bool delay_clear_requested_ = false;

    std::mutex state_mutex_;
    bool has_odom_stamp_ = false;
    bool has_world_to_map_tf_ = false;
    bool has_world_to_vehicle_pose_ = false;
    rclcpp::Time latest_odom_stamp_;
    tf2::Transform t_world_map_;
    tf2::Transform t_world_vehicle_;
    bool dirty_ = true;

    // 主存储：id -> cone，支持 O(1) 增删改。
    std::unordered_map<uint32_t, common::ConeRecord> cone_table_;
    // 发布顺序缓存：保证输出顺序稳定，不受哈希桶顺序影响。
    std::vector<uint32_t> publish_order_;
    // 增量修改请求队列：发布前统一应用。
    std::vector<common::UpdateOp> pending_ops_;
    // 已构建好的发布缓存：无改动时直接复用。
    lidar_msgs::msg::LidarOutput cached_output_msg_;

    rclcpp::Publisher<lidar_msgs::msg::LidarOutput>::SharedPtr lidar_output_pub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sim_odom_sub_;
    rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr racecar_event_sub_;
    rclcpp::TimerBase::SharedPtr publish_timer_;

    // 地图侧处理模块：负责可见裁减/噪声占位/增量建图操作生成。
    lidar_output_pub::LidarOutputMapProcessor map_processor_;

    // TrackB（定位）模式：/lidar_output 输出静态全局图（启动时一次性噪声），
    // 不再走增量建图（map_processor_ 仅 TrackA 使用）。
    bool global_map_mode_ = false;
    // LoadProcessorConfig 解析出的配置副本（TrackB 一次性噪声读取 position_noise）。
    lidar_output_pub::LidarOutputMapProcessor::Config config_;
};

} // namespace has
