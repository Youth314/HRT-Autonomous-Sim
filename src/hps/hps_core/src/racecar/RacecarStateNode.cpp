#include "hps_core/racecar/RacecarStateNode.h"
#include "hps_core/racecar/RacecarStateMachine.hpp"

namespace hps
{
    RacecarStateNode::RacecarStateNode() : common::ManagedNode("racecar_state_node")
    {
        RCLCPP_DEBUG(this->get_logger(), "RacecarStateNode initialized");

        // 注册状态变化回调函数（发布状态消息）
        state_machine_.RegisterStateChangeCallback(std::bind(&RacecarStateNode::PublishState, this, std::placeholders::_1));

        // 创建订阅者，订阅事件（这里的话题名之所以用 /core，是因为虽然话题的发布者来自各层，但这里进行处理的是 core 层 ）
        event_subscription_ = this->create_subscription<std_msgs::msg::String>(
            "/core/racecar_event", 10,
            std::bind(&RacecarStateNode::OnEventMsg, this, std::placeholders::_1));

        // 创建发布者，发布车辆状态
        state_publisher_ = this->create_publisher<std_msgs::msg::String>("/core/racecar_state", 10);    
    }

    void RacecarStateNode::PublishState(RacecarStateMachine::State state)
    {
        auto state_msg = std_msgs::msg::String();
        state_msg.data = state_machine_.StateToString(state);
        state_publisher_->publish(state_msg);
    }

    void RacecarStateNode::OnEventMsg(const std_msgs::msg::String::SharedPtr msg)
    {
        const std::string &event_str = msg->data;
        if (event_str == "LOADED") {
            state_machine_.HandleEvent(RacecarStateMachine::Event::LOADED);
            // RCLCPP_INFO(this->get_logger(), "Received event: LOADED");
        } else if (event_str == "INITIALIZED") {
            state_machine_.HandleEvent(RacecarStateMachine::Event::INITIALIZED);
            // RCLCPP_INFO(this->get_logger(), "Received event: INITIALIZED");
        } else if (event_str == "START") {
            state_machine_.HandleEvent(RacecarStateMachine::Event::START);
            // RCLCPP_INFO(this->get_logger(), "Received event: START");
        } else if (event_str == "COMPLETE") {
            state_machine_.HandleEvent(RacecarStateMachine::Event::COMPLETE);
            // RCLCPP_INFO(this->get_logger(), "Received event: COMPLETE");
        } else if (event_str == "EBS_TRIGGERED") {
            state_machine_.HandleEvent(RacecarStateMachine::Event::EBS_TRIGGERED);
            // RCLCPP_INFO(this->get_logger(), "Received event: EBS_TRIGGERED");
        } else if (event_str == "RESET") {
            state_machine_.HandleEvent(RacecarStateMachine::Event::RESET);
            // RCLCPP_INFO(this->get_logger(), "Received event: RESET");
        } else {
            RCLCPP_WARN(this->get_logger(), "Unknown event received: '%s'", event_str.c_str());
        }
    }

} // namespace hps