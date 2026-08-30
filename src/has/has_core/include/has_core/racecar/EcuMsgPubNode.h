#pragma once

#include <rclcpp/subscription.hpp>
#include <std_msgs/msg/string.hpp>

#include <can_msgs/msg/ecu_msg.hpp>

#include "has_core/common/ManagedNode.hpp"

namespace has {

class EcuMsgPubNode : public common::ManagedNode {
  public:
    EcuMsgPubNode();

  private:
    void OnEventMsg(const std_msgs::msg::String::SharedPtr msg);
    void PublishEcuMsg();

    std::string topic_name_ = "/ECU_msg"; // 发布话题名参数
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr event_subscription_;
    rclcpp::Publisher<can_msgs::msg::EcuMsg>::SharedPtr ecu_msg_publisher_;
};

} // namespace has