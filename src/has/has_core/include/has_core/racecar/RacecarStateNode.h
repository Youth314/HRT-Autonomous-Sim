#pragma once

#include <rclcpp/subscription.hpp>
#include <std_msgs/msg/detail/string__struct.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>

#include <has_msgs/msg/racecar_state_info.hpp>

#include "has_core/common/ManagedNode.hpp"
#include "has_core/racecar/RacecarStateMachine.hpp"

namespace has
{

class RacecarStateNode : public common::ManagedNode
{
public:
    RacecarStateNode();

private:
    RacecarStateMachine state_machine_;

    // 创建发布者，发布车辆状态
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_publisher_;
    // 富消息发布者：/core/racecar_state/info（has_msgs 层内话题，不跨 ros_gz_bridge；
    // transient_local 保证后加入的订阅者立即收到最新状态）
    rclcpp::Publisher<has_msgs::msg::RacecarStateInfo>::SharedPtr state_info_publisher_;
    void PublishState(RacecarStateMachine::State state);

    // 上一状态（初始与状态机一致）；仅在状态切换时更新
    std::string last_state_{"UNLOADED"};
    // 最近一次收到的事件字符串：作为本次状态切换的触发源写入富消息
    std::string pending_event_;

    // 创建订阅者，订阅事件
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr event_subscription_;
    void OnEventMsg(const std_msgs::msg::String::SharedPtr msg);

    
};








} // namespace has