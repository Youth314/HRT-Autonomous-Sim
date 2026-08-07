#pragma once

#include <tf2_msgs/msg/tf_message.hpp>
#include <yaml-cpp/yaml.h>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2/LinearMath/Transform.h>
#include <string>
#include <mutex>

#include "hps_core/common/ManagedNode.hpp"

namespace hps {

// 这个类本来应该读取从 world/pose/info 桥接的 /sim/tf 话题中的消息并筛选
// 但是由于 gazebo 不提供完整的 TF 消息，所以现在直接按照硬编码的 TF 配置文件发布
// 这里的订阅其实是没用的
class TFPubNode : public common::ManagedNode {
public:
  TFPubNode();
  ~TFPubNode();

private:
  // 发布 /tf 话题
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr tf_pub_;
  void publishTF();

  // 发布 /tf_static 话题
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_pub_;
  void publishTFStatic();

  // 订阅 /sim/odom 话题，获取车辆位姿用于计算 map->base_link 变换
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg);
  std::mutex odom_mutex_;
  nav_msgs::msg::Odometry::SharedPtr latest_odom_msg_;
  bool has_odom_data_ = false;

  void onTimer();

  // YAML 配置相关
  YAML::Node tf_configs_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
  bool static_published_ = false;
  bool loadTFConfig();
  void appendTransform(const YAML::Node& transform_config, tf2_msgs::msg::TFMessage& tf_msg, bool is_static);
  bool appendWorldToMapFromLaunch(tf2_msgs::msg::TFMessage& tf_msg);
  bool appendMapToBaseLinkFromOdom(tf2_msgs::msg::TFMessage& tf_msg);

  // 动态 TF 时间戳来源（来自 tf.yaml 的 timestamp_source，loadTFConfig 读取）：
  //   "sim"    —— 用 odom 消息的 sim 时间戳（与点云/odom 同源，foxglove 可精确匹配）
  //   "system" —— 用墙钟 get_clock()->now()（旧行为）
  // 默认 sim。详见 docs/design/timestamp-system.md
  std::string timestamp_source_ = "sim";

  // world<->map 变换缓存（TrackProvider 提供）。map 原点 = INS(base_link/CG) 发车
  // 时刻，方向 x 右 / y 前 / z 上；world_to_map_ 满足 p_world = world_to_map_ * p_map。
  bool LoadWorldToMap();
  tf2::Transform world_to_map_;
  bool has_world_to_map_ = false;

  // 雷达挂载（racecar.yaml sensors.lidar，相对 base_link/CG）：
  // 用于发布静态 base_link->lidar TF，单一真源见 docs/design/coordinate-system.md
  struct LidarMount { double x, y, z, roll, pitch, yaw; };
  bool LoadLidarMount();
  bool AppendBaseLinkToLidar(tf2_msgs::msg::TFMessage& tf_msg);
  bool lidar_mount_loaded_ = false;
  LidarMount lidar_mount_{};
};

} // namespace hps
