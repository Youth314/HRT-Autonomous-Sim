#include "hps_core/racecar/EcuMsgPubNode.h"

#include <functional>

namespace hps {

EcuMsgPubNode::EcuMsgPubNode() : common::ManagedNode("ecu_msg_pub_node") {
    RCLCPP_DEBUG(this->get_logger(), "EcuMsgPubNode initialized");

    this->declare_parameter<std::string>("topic_name", topic_name_);
    topic_name_ = this->get_parameter("topic_name").as_string();

    event_subscription_ = this->create_subscription<std_msgs::msg::String>(
        "/core/racecar_event",
        10,
        std::bind(&EcuMsgPubNode::OnEventMsg, this, std::placeholders::_1));

    ecu_msg_publisher_ = this->create_publisher<can_msgs::msg::EcuMsg>(topic_name_, 10);
}

void EcuMsgPubNode::OnEventMsg(const std_msgs::msg::String::SharedPtr msg) {
    if (msg->data != "START") {
        return;
    }

    PublishEcuMsg();
}

void EcuMsgPubNode::PublishEcuMsg() {
    can_msgs::msg::EcuMsg ecu_msg;
    ecu_msg.res_go = true;
    ecu_msg_publisher_->publish(ecu_msg);
}

} // namespace hps