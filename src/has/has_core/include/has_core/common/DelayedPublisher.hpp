#pragma once

#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <utility>

#include <rclcpp/time.hpp>

namespace has
{
namespace common
{

// 输出延迟发布缓冲：对"每个发布周期算好的一帧"做 sim 时间基准的延迟放行。
//
// 语义（与 gz 侧命令延迟线 RacecarController::ResolveDelayedCommand 一致）：
//   输出的数据年龄 = 送达时参考 sim 时间 − 消息源 sim 时间戳。
// 用法：节点算好一帧并打好源 sim 戳后 Push(msg, release_stamp) 入队；
//      每个发布 tick 用 GetDue(ref_stamp) 取应发布的帧（release_stamp ≤ ref_stamp 的最新一条）。
//      release_stamp 通常 = 源戳 + 延迟，由节点按自身延迟策略计算——本类不含任何延迟策略。
//      参考钟 ref_stamp 统一传节点时钟 this->now()（use_sim_time 下即 sim 时间）：
//      与 create_timer 同源，暂停时定时器与 now() 同步冻结 → 延迟缓冲自然停发、恢复后继续。
//
// 约束：
//   1) Push/GetDue 必须在同一个发布定时器线程调用（各节点发布路径天然满足）。
//   2) 只延送达、不改写消息时间戳——header.stamp 保持源 sim 戳，数据年龄才可测。
template <typename MsgT>
class DelayedPublisher
{
public:
    // max_delay_s：预期最大延迟（秒），仅用于缓冲容量 = ceil(max_delay*rate)+1；
    // delay<=0 时退化为单槽直通（GetDue 恒返回最新入队帧，行为透明）。
    void Configure(double max_delay_s, double publish_rate_hz)
    {
        max_delay_s_ = std::max(0.0, max_delay_s);
        const double rate = std::max(1.0, publish_rate_hz);
        capacity_ = static_cast<std::size_t>(std::ceil(max_delay_s_ * rate)) + 1;
        if (capacity_ < 1)
        {
            capacity_ = 1;
        }
        buffer_.clear();
    }

    // 本帧入队（release_stamp 为期望放行时刻，通常 = 源戳 + 延迟）。直通时仅保留最新一槽。
    void Push(const MsgT& msg, const rclcpp::Time& release_stamp)
    {
        if (max_delay_s_ <= 0.0)
        {
            buffer_.clear();
            buffer_.emplace_back(release_stamp.nanoseconds(), msg);
            return;
        }
        buffer_.emplace_back(release_stamp.nanoseconds(), msg);
        while (buffer_.size() > capacity_)
        {
            buffer_.pop_front();
        }
    }

    // 返回应发布的帧：release_stamp ≤ ref_stamp 中最新的一条；无可发帧返回 nullptr
    //（启动期缓冲未填满时不发布，属预期）。delay<=0 时返回最新入队帧。
    const MsgT* GetDue(const rclcpp::Time& ref_stamp)
    {
        if (buffer_.empty())
        {
            return nullptr;
        }
        if (max_delay_s_ <= 0.0)
        {
            return &buffer_.back().second;
        }
        const int64_t ref_ns = ref_stamp.nanoseconds();
        const MsgT* best = nullptr;
        int64_t best_release = std::numeric_limits<int64_t>::min();
        for (auto& entry : buffer_)
        {
            if (entry.first <= ref_ns && entry.first > best_release)
            {
                best = &entry.second;
                best_release = entry.first;
            }
        }
        return best;
    }

    // 清空缓冲（例如车辆 RESET 后丢弃重置前的滞留消息）。需在发布线程调用。
    void Clear()
    {
        buffer_.clear();
    }

private:
    double max_delay_s_ = 0.0;
    std::size_t capacity_ = 1;
    std::deque<std::pair<int64_t, MsgT>> buffer_;
};

} // namespace common
} // namespace has
