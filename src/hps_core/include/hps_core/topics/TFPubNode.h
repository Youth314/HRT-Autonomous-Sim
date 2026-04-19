#pragma once

#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <yaml-cpp/yaml.h>
#include <string>

namespace hps {

// 这个类本来应该读取从 world/pose/info 桥接的 /sim/tf 话题中的消息并筛选
// 但是由于 gazebo 不提供完整的 TF 消息，所以现在直接按照硬编码的 TF 配置文件发布
// 这里的订阅其实是没用的
class TFPubNode : public rclcpp::Node {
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

  void onTimer();

  // YAML 配置相关
  std::string tf_config_path_;
  YAML::Node tf_configs_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
  bool static_published_ = false;
  bool loadTFConfig(const std::string& config_path);
  void appendTransform(const YAML::Node& transform_config, tf2_msgs::msg::TFMessage& tf_msg, bool is_static);
  bool appendWorldToMapFromLaunch(tf2_msgs::msg::TFMessage& tf_msg);
};

} // namespace hps
