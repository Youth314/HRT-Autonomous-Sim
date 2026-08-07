#pragma once

#include <cstdint>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include "hps_core/common/ManagedNode.hpp"

#include "hps_core/topics/sense_cone_bbox_pub/SenseConeBBoxMapProcessor.h"
#include "hps_core/topics/sense_cone_bbox_pub/SenseConeBBoxTypes.hpp"
#include "hps_core/common/DelayConfig.hpp"
#include "hps_core/common/DelayedPublisher.hpp"

#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_msgs/msg/tf_message.hpp"
#include <jsk_recognition_msgs/msg/bounding_box_array.hpp>

#include <tf2/LinearMath/Transform.h>

namespace hps
{

class SenseConeBBoxPubNode : public common::ManagedNode
{
public:
    SenseConeBBoxPubNode();

private:
    // 从 JSON 文件加载初始地图
    bool LoadInitialMapFromJson();
    // 从 hps_core/config/sense_cone_bbox_pub.yaml 加载激光雷达、bbox 与发布时间戳配置
    bool LoadProcessorConfig();
    // 读取输出延迟配置（sense_cone_bbox_pub.yaml 的 delay 段）
    bool LoadDelayConfig();
    // 缓存激光雷达时间戳，仅在时间戳来源配置为 lidar 时用于 /sense_cone_bbox 的消息时间
    void OnLidarPoints(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    // 订阅 /tf_static，提取 world->map 变换
    void OnTfStatic(const tf2_msgs::msg::TFMessage::SharedPtr msg);
    // 订阅 /sim/odom，获取车辆在 world 下位姿
    void OnSimOdom(const nav_msgs::msg::Odometry::SharedPtr msg);

    void OnPublishTimer();
    bool ApplyPendingOps(); // 应用所有待处理的增量修改，返回是否有改动
    void RebuildCachedOutput(const rclcpp::Time& stamp); // 从 detection_table_ 重建发布缓存
    void RefreshHeaderStamp(const rclcpp::Time& stamp); // 仅更新 cached_output_msg_ 的 header.stamp
    static std::string ResolveClassIdFromLabel(int label);

    int publish_rate_hz_ = 10; // 发布 /sense_cone_bbox 的频率
    std::string topic_name_ = "/sense_cone_bbox"; // 发布话题名参数
    std::string timestamp_source_ = "System"; // 发布时间戳来源（System/Lidar）

    // 输出延迟（sense_cone_bbox_pub.yaml 的 delay 段；delay>0 时戳强制用 odom sim 戳）
    common::DelayConfig delay_cfg_;
    common::DelayedPublisher<jsk_recognition_msgs::msg::BoundingBoxArray> delay_pub_;

    std::mutex state_mutex_;
    bool has_lidar_stamp_ = false;
    rclcpp::Time latest_lidar_stamp_;
    bool has_odom_stamp_ = false;
    rclcpp::Time latest_odom_stamp_;
    bool has_world_to_map_tf_ = false;
    bool has_world_to_vehicle_pose_ = false;
    bool dirty_ = true;

    // tf 中的 world->map，与 /sim/odom 中的 world->vehicle 组合用于计算 map->lidar 位姿
    tf2::Transform t_world_map_;
    tf2::Transform t_world_vehicle_;

    // 主存储：id -> detection，支持 O(1) 增删改。
    std::unordered_map<uint32_t, sense_cone_bbox_pub::DetectionRecord> detection_table_;
    // 发布顺序缓存：保证输出顺序稳定，不受哈希桶顺序影响。
    std::vector<uint32_t> publish_order_;
    // 增量修改请求队列：发布前统一应用。
    std::vector<sense_cone_bbox_pub::UpdateOp> pending_ops_;
    // 已构建好的发布缓存：无改动时直接复用。
    jsk_recognition_msgs::msg::BoundingBoxArray cached_output_msg_;

    rclcpp::TimerBase::SharedPtr publish_timer_;
    rclcpp::Publisher<jsk_recognition_msgs::msg::BoundingBoxArray>::SharedPtr sense_cone_bbox_pub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_points_sub_;
    rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sim_odom_sub_;

    // 地图侧处理模块：负责可见裁减/噪声占位/当前帧检测操作生成。
    sense_cone_bbox_pub::SenseConeBBoxMapProcessor map_processor_;
};

} // namespace hps
