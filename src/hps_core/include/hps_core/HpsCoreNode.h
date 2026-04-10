#pragma once

#include <rcl_interfaces/srv/detail/set_parameters__struct.hpp>
#include <rclcpp/client.hpp>
#include <rclcpp/parameter_client.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/rate.hpp>
#include <rclcpp/rclcpp.hpp>

#include <std_msgs/msg/detail/string__struct.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>
#include <lifecycle_msgs/srv/change_state.hpp>

#include "hps_msgs/msg/start_config.hpp"

namespace hps
{

// 仿真核心系统，负责启动各种仿真相关的进程
class HpsCoreNode : public rclcpp::Node
{
public:
    HpsCoreNode();
    ~HpsCoreNode() override = default;

    void spin()
    {
        rclcpp::Rate loop_rate(20);
        while (rclcpp::ok() && !stop_requested_)
        {
            rclcpp::spin_some(this->get_node_base_interface());
            loop_rate.sleep();
        }
    }

private:
    bool stop_requested_ = false; // 用于接收停止 Gazebo 的请求
    
    // ================= ROS2 通信 =================
    void CreateAllSubscription(); // 创建所有订阅器
    void CreateAllPublisher(); // 创建所有发布器
    // GUI

    // 关闭仿真
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr shutdown_simulation_subscription_;
    void OnShutdownSimulation(const std_msgs::msg::Empty::SharedPtr msg);

    // Core
    // 核心关闭
    rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr shutdown_publisher_;

};

}  // namespace hps