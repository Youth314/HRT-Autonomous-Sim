#include "hps_core/HpsCoreNode.h"

#include <rclcpp/logging.hpp>

namespace hps
{

HpsCoreNode::HpsCoreNode() : Node("hps_core_node")
{
    RCLCPP_INFO(this->get_logger(), "HpsCoreNode has been started.");
    
    CreateAllSubscription();
    CreateAllPublisher();
}

void HpsCoreNode::CreateAllSubscription()
{
    // 关闭仿真
    shutdown_simulation_subscription_ = this->create_subscription<std_msgs::msg::Empty>(
        "/gui/shutdown_simulation", 10,
        std::bind(&HpsCoreNode::OnShutdownSimulation, this, std::placeholders::_1));

}

void HpsCoreNode::CreateAllPublisher()
{
    // 核心关闭
    shutdown_publisher_ = this->create_publisher<std_msgs::msg::Empty>(
        "/core/shutdown", 10);

}

void HpsCoreNode::OnShutdownSimulation(const std_msgs::msg::Empty::SharedPtr msg)
{
    (void)msg;

    RCLCPP_INFO(this->get_logger(), "Received shutdown simulation request. Stopping all processes...");
    
    // 设置停止标志，结束主循环
    stop_requested_ = true;
}

} // namespace hps
