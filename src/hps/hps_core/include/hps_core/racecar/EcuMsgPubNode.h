#pragma once

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/subscription.hpp>
#include <std_msgs/msg/string.hpp>

#include <can_msgs/msg/ecu_msg.hpp>

namespace hps {

class EcuMsgPubNode : public rclcpp::Node {
  public:
    EcuMsgPubNode();

  private:
    void OnEventMsg(const std_msgs::msg::String::SharedPtr msg);
    void PublishEcuMsg();

    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr event_subscription_;
    rclcpp::Publisher<can_msgs::msg::EcuMsg>::SharedPtr ecu_msg_publisher_;
};

} // namespace hps