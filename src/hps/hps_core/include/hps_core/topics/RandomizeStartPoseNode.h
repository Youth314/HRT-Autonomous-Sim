#pragma once

#include <memory>
#include <string>
#include <utility>

#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "hps_core/common/ManagedNode.hpp"

namespace hps
{

// 随机发车位姿节点：提供 /randomize_start_pose 服务。
// 调用时以 track.json 蓝图 start_pose 为基准，在车体系内随机横向/纵向/yaw 偏移
// 生成新位姿，并覆写回 launch.yaml 的 track.start_pose（下游 spawn / TrackProvider 天然一致）。
// 数据来源：
//   - 基准位姿：track.json 蓝图 start_pose（稳定基准，不随上次随机结果漂移）
//   - 采样范围：hps_core/config/start_pose_random.yaml（lateral/longitudinal/yaw_range）
//   - 随机种子：launch.yaml track.start_pose_random.seed（>=0 可复现；-1/缺省 时间播种）
class RandomizeStartPoseNode : public common::ManagedNode
{
public:
    RandomizeStartPoseNode();
    ~RandomizeStartPoseNode() override = default;

protected:
    // 一次性模式（参数 randomize_on_start=true，headless 用）：
    // 启动即随机化并覆写 launch.yaml，随后退出，方便 agent 以单条命令完成随机化。
    void OnStart() override;

private:
    void OnRandomize(const std::shared_ptr<rmw_request_id_t> request_header,
                     const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                     const std::shared_ptr<std_srvs::srv::Trigger::Response> response);

    void OnReset(const std::shared_ptr<rmw_request_id_t> request_header,
                 const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                 const std::shared_ptr<std_srvs::srv::Trigger::Response> response);

    // 核心逻辑：读基准/采样/覆写 launch.yaml。返回 (成功, 描述消息)。
    std::pair<bool, std::string> RandomizeStartPose();

    // 复位逻辑：以 track.json 蓝图 start_pose 为真实值覆写 launch.yaml 的
    // track.start_pose（撤销随机化）。返回 (成功, 描述消息)。
    std::pair<bool, std::string> ResetStartPose();

    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_service_;
    // 一次性模式的延迟退出定时器（避免在 spin 前直接 shutdown 导致 context 失效）。
    rclcpp::TimerBase::SharedPtr once_timer_;
};

} // namespace hps
