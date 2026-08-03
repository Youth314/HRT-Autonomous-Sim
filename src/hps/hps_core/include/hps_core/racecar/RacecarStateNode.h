#pragma once

#include <rclcpp/subscription.hpp>
#include <std_msgs/msg/detail/string__struct.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>

#include "hps_core/common/ManagedNode.hpp"
#include "hps_core/racecar/RacecarStateMachine.hpp"

namespace hps
{

class RacecarStateNode : public common::ManagedNode
{
public:
    RacecarStateNode();

private:
    RacecarStateMachine state_machine_;

    // 创建发布者，发布车辆状态
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_publisher_;
    void PublishState(RacecarStateMachine::State state);

    // 创建订阅者，订阅事件
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr event_subscription_;
    void OnEventMsg(const std_msgs::msg::String::SharedPtr msg);

    
};








} // namespace hps