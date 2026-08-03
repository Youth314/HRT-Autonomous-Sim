#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace hps
{
namespace common
{

// 轻量生命周期基类。
// 目标不是完整实现 ROS 托管生命周期，而是给节点一个统一的
// "运行中 / 关闭中 / 已关闭" 相位状态机 + 受控的关闭入口：
//   - 每节点提供 ~/shutdown 服务（std_srvs/srv/Trigger），
//     调用后先执行 OnStop() 清理，再触发进程安全退出；
//   - Ctrl+C 的 SIGINT 路径（spin 返回）也会统一走 Stop() 清理。
class ManagedNode : public rclcpp::Node
{
public:
    enum class Phase : std::uint8_t
    {
        kIdle,     // 构造完成，尚未 Start()
        kRunning,  // OnStart() 完成，正常运行
        kStopping, // 收到关闭请求，正在执行 OnStop()
        kStopped,  // OnStop() 完成，等待退出
    };

    explicit ManagedNode(const std::string& node_name, bool enable_shutdown_service = true);

    ~ManagedNode() override = default;

    // 生命周期入口，在子类构造函数末尾调用。
    void Start();

    // 停止（幂等）：kRunning -> kStopping -> OnStop() -> kStopped。
    void Stop();

    bool IsRunning() const
    {
        return phase_.load() == Phase::kRunning;
    }

    Phase GetPhase() const
    {
        return phase_.load();
    }

    // 是否已进入关闭流程（供回调/定时器快速短路，例如停止继续发布）。
    bool ShouldShutdown() const
    {
        return phase_.load() >= Phase::kStopping;
    }

protected:
    // 子类可覆写的生命周期钩子，默认空实现。
    virtual void OnStart() {}
    virtual void OnStop() {}

private:
    void OnShutdownService(const std::shared_ptr<rmw_request_id_t> request_header,
                           const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                           const std::shared_ptr<std_srvs::srv::Trigger::Response> response);

    std::atomic<Phase> phase_{Phase::kIdle};
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr shutdown_service_;
};

inline ManagedNode::ManagedNode(const std::string& node_name, bool enable_shutdown_service)
: rclcpp::Node(node_name)
{
    RCLCPP_DEBUG(this->get_logger(), "%s has been initialized.", node_name.c_str());

    if (!enable_shutdown_service)
    {
        return;
    }

    shutdown_service_ = this->create_service<std_srvs::srv::Trigger>(
        "~/shutdown",
        std::bind(&ManagedNode::OnShutdownService, this,
            std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
    RCLCPP_INFO(this->get_logger(), "Shutdown service available at %s",
        shutdown_service_->get_service_name());
}

inline void ManagedNode::Start()
{
    Phase expected = Phase::kIdle;
    if (!phase_.compare_exchange_strong(expected, Phase::kRunning))
    {
        return;
    }
    OnStart();
    RCLCPP_INFO(this->get_logger(), "Node started.");
}

inline void ManagedNode::Stop()
{
    Phase expected = Phase::kRunning;
    if (!phase_.compare_exchange_strong(expected, Phase::kStopping))
    {
        return;
    }
    RCLCPP_INFO(this->get_logger(), "Node is shutting down.");
    OnStop();
    phase_ = Phase::kStopped;
    RCLCPP_INFO(this->get_logger(), "Node stopped.");
}

inline void ManagedNode::OnShutdownService(
    const std::shared_ptr<rmw_request_id_t>,
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    const std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
    if (phase_.load() >= Phase::kStopping)
    {
        response->success = true;
        response->message = "already shutting down";
        return;
    }

    Stop();
    response->success = true;
    response->message = "shutdown requested, exiting";

    // 不在回调内直接 rclcpp::shutdown()：单线程 executor 下可能导致
    // 服务响应无法送达客户端或死锁。用分离线程延迟退出，保证响应先返回。
    std::thread([]() {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        rclcpp::shutdown();
    }).detach();
}

} // namespace common
} // namespace hps
