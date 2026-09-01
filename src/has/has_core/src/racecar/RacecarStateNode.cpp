#include "has_core/racecar/RacecarStateNode.h"
#include "has_core/racecar/RacecarStateMachine.hpp"

namespace has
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

        // 创建发布者，发布车辆状态（跨桥契约：仅状态名，std_msgs/String 为
        // ros_gz_bridge 支持的标准类型）
        state_publisher_ = this->create_publisher<std_msgs::msg::String>("/core/racecar_state", 10);

        // 创建富消息发布者（层内话题，不跨桥；transient_local：后加入的订阅者
        // 立即收到最新状态，无需等下一次切换）
        state_info_publisher_ = this->create_publisher<has_msgs::msg::RacecarStateInfo>(
            "/core/racecar_state/info", rclcpp::QoS(10).transient_local());
    }

    void RacecarStateNode::PublishState(RacecarStateMachine::State state)
    {
        const std::string state_str = state_machine_.StateToString(state);

        auto state_msg = std_msgs::msg::String();
        state_msg.data = state_str;
        state_publisher_->publish(state_msg);

        // 富消息：状态 + 上一状态 + 触发事件（pending_event_ 在 OnEventMsg 中
        // 先于 HandleEvent 记录，仅状态实际切换时被消费）
        auto info_msg = has_msgs::msg::RacecarStateInfo();
        info_msg.stamp = this->now();
        info_msg.state = state_str;
        info_msg.previous_state = this->last_state_;
        info_msg.trigger_event = this->pending_event_;
        this->pending_event_.clear();
        state_info_publisher_->publish(info_msg);

        this->last_state_ = state_str;
    }

    void RacecarStateNode::OnEventMsg(const std_msgs::msg::String::SharedPtr msg)
    {
        const std::string &event_str = msg->data;
        // 先记录事件：若本次事件触发状态切换，PublishState 将其作为 trigger_event 写入富消息
        this->pending_event_ = event_str;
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
            this->pending_event_.clear(); // 未知事件不构成触发源
        }
    }

} // namespace has