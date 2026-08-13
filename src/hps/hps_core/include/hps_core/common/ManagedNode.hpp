#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <thread>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <yaml-cpp/yaml.h>

namespace hps
{
namespace common
{

// 基础节点工具类 = 轻量生命周期 + 系统配置读取（可选能力）。
// 生命周期部分目标不是完整实现 ROS 托管生命周期，而是给节点一个统一的
// "运行中 / 关闭中 / 已关闭" 相位状态机 + 受控的关闭入口：
//   - 每节点提供 ~/shutdown 服务（std_srvs/srv/Trigger），
//     调用后先执行 OnStop() 清理，再触发进程安全退出；
//   - Ctrl+C 的 SIGINT 路径（spin 返回）也会统一走 Stop() 清理。
// 配置读取是可选能力：不需要系统配置的节点（纯订阅/可视化等）不调用
// LoadPackageYaml / DeclarePublishRate / DeclareTopicName 即可，不引入
// 任何额外成员或启动开销。系统配置的定位与分类见 CLAUDE.md 配置章节。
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
    // ── 系统配置读取（可选能力，见 CLAUDE.md 配置分类）────────────────────

    // 从指定包的 install/share 目录加载 YAML 配置文件（系统配置）。
    // 失败时打日志并返回 std::nullopt，调用方决定回退策略（fail-fast 或降级）。
    std::optional<YAML::Node> LoadPackageYaml(
        const std::string& package_name, const std::string& filename);

    // 声明 publish_rate 参数（launch 传入，供 GUI/launch.yaml 覆盖），
    // 读取并校验：<=0 回退到 default_hz。返回最终生效频率（Hz）。
    int DeclarePublishRate(int default_hz = 10);

    // 声明 topic_name 参数，返回最终生效话题名（缺省用 default_topic）。
    std::string DeclareTopicName(const std::string& default_topic);

    // 子类可覆写的生命周期钩子，默认空实现。
    virtual void OnStart() {}
    virtual void OnStop() {}

    // 全局 RESET 钩子：车辆状态机进入 INITIALIZING（RESET 或首次启动）时触发。
    // 需要重读 launch.yaml / TrackProvider 的节点覆写此钩子完成重载；默认空实现。
    virtual void OnReset() {}

private:
    void OnShutdownService(const std::shared_ptr<rmw_request_id_t> request_header,
                           const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                           const std::shared_ptr<std_srvs::srv::Trigger::Response> response);

    // /core/racecar_state 订阅回调：命中 "INITIALIZING" 时触发 OnReset()。
    // 命名为 OnRacecarStateReset 以避免与子类（如 PlanningSimulatorNode）自有的
    // OnRacecarState 回调同名冲突。
    void OnRacecarStateReset(const std_msgs::msg::String::SharedPtr msg);

    std::atomic<Phase> phase_{Phase::kIdle};
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr shutdown_service_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr reset_subscription_;
};

inline ManagedNode::ManagedNode(const std::string& node_name, bool enable_shutdown_service)
: rclcpp::Node(node_name)
{
    RCLCPP_DEBUG(this->get_logger(), "%s has been initialized.", node_name.c_str());

    // 全局 RESET：订阅车辆状态，进入 INITIALIZING 时触发 OnReset() 重载。
    // 无论是否启用 shutdown 服务都订阅（RESET 是全局语义，与关闭能力正交）。
    reset_subscription_ = this->create_subscription<std_msgs::msg::String>(
        "/core/racecar_state", 10,
        std::bind(&ManagedNode::OnRacecarStateReset, this, std::placeholders::_1));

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

inline void ManagedNode::OnRacecarStateReset(const std_msgs::msg::String::SharedPtr msg)
{
    if (msg->data == "INITIALIZING")
    {
        OnReset();
    }
}

inline std::optional<YAML::Node> ManagedNode::LoadPackageYaml(
    const std::string& package_name, const std::string& filename)
{
    std::string path;
    try
    {
        path = ament_index_cpp::get_package_share_directory(package_name) + "/config/" + filename;
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(this->get_logger(), "package share not found for %s: %s",
            package_name.c_str(), e.what());
        return std::nullopt;
    }

    try
    {
        return YAML::LoadFile(path);
    }
    catch (const std::exception& e)
    {
        RCLCPP_WARN(this->get_logger(), "Failed to load %s (%s), using defaults.",
            path.c_str(), e.what());
        return std::nullopt;
    }
}

inline int ManagedNode::DeclarePublishRate(int default_hz)
{
    this->declare_parameter<int>("publish_rate", default_hz);
    int rate_hz = this->get_parameter("publish_rate").as_int();
    if (rate_hz <= 0)
    {
        RCLCPP_WARN(this->get_logger(), "Invalid publish_rate=%d, fallback to %d Hz.",
            rate_hz, default_hz);
        rate_hz = default_hz;
    }
    return rate_hz;
}

inline std::string ManagedNode::DeclareTopicName(const std::string& default_topic)
{
    this->declare_parameter<std::string>("topic_name", default_topic);
    return this->get_parameter("topic_name").as_string();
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
