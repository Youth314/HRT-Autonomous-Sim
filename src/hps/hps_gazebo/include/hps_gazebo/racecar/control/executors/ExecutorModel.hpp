#pragma once

#include "hps_gazebo/racecar/RacecarData.hpp"
#include "hps_gazebo/racecar/datastruct/RacecarWheel.hpp"
#include "hps_gazebo/racecar/datastruct/RacecarCommand.hpp"

#include <deque>
#include <utility>

// 执行器模型基类：
// - Step 为模板方法：先执行命令延迟线（基于仿真时间的零阶保持），
//   将生效命令写入 controlCmd，再调用派生类的 OnStep 完成具体执行器动态；
// - 派生类只需重写 OnStep，读取 controlCmd 时拿到的即为延迟后的命令。
class ExecutorModel
{
public:
    ExecutorModel()
    {
        this->ResetCommandDelay();
    }

    virtual ~ExecutorModel() = default;

    void SetParams(const RacecarParams& params) { this->params = params; }

    // 写入原始（未延迟）控制指令
    void SetControlCmd(const ControlCommand& cmd) { this->rawControlCmd = cmd; }

    void SetWheelState(const RacecarWheel& wheelState) { this->wheelState = wheelState; }
    const RacecarWheel& GetWheelState() const { return this->wheelState; }

    // 设置命令延迟时长（秒），负值钳到 0（即无延迟）
    void SetCommandDelay(double delay)
    {
        this->commandDelay = delay > 0.0 ? delay : 0.0;
    }

    // 重置命令延迟线：清空历史并以零命令播种，
    // 复位后 commandDelay 秒内生效命令保持为零（与 Reset 清空命令的语义一致）
    void ResetCommandDelay()
    {
        this->commandSimTime = 0.0;
        this->commandHistory.clear();
        this->commandHistory.emplace_back(0.0, ControlCommand{});
        this->lastPushedCmd = ControlCommand{};
    }

    // 模板方法：命令延迟线 + 派生类执行器动态
    void Step(double dt)
    {
        if(dt <= 0.0)
            return;

        // 快速路径：无延迟时直接透传原始命令
        if(this->commandDelay <= 0.0)
        {
            this->controlCmd = this->rawControlCmd;
            this->OnStep(dt);
            return;
        }

        this->commandSimTime += dt;

        // 仅在命令变化时记录变化点（值比较：命令仅两个 double，拷贝无浮点误差）
        if(this->rawControlCmd.linear_velocity != this->lastPushedCmd.linear_velocity ||
           this->rawControlCmd.steering_angle != this->lastPushedCmd.steering_angle)
        {
            this->commandHistory.emplace_back(this->commandSimTime, this->rawControlCmd);
            this->lastPushedCmd = this->rawControlCmd;
        }

        // 取 commandSimTime - commandDelay 时刻生效的命令（零阶保持）：
        // 弹出已过期的变化点，使队首即为目标时刻正在生效的命令
        const double targetTime = this->commandSimTime - this->commandDelay;
        while(this->commandHistory.size() >= 2 && this->commandHistory[1].first <= targetTime)
            this->commandHistory.pop_front();

        this->controlCmd = this->commandHistory.front().second;
        this->OnStep(dt);
    }

protected:
    // 派生类执行器动态（原 Step），读取 controlCmd 即为延迟后的生效命令
    virtual void OnStep(double dt)
    {
        (void)dt;
    }

    ControlCommand rawControlCmd; // 原始（未延迟）控制指令
    ControlCommand controlCmd; // 生效控制指令（经命令延迟线）
    RacecarWheel wheelState; // 当前轮状态
    RacecarParams params; // 车辆参数

private:
    double commandDelay = 0.0; // 命令延迟时长（秒）
    double commandSimTime = 0.0; // 延迟线使用的仿真时间（dt 累加）
    std::deque<std::pair<double, ControlCommand>> commandHistory; // 命令变化点队列（入队时刻, 命令）
    ControlCommand lastPushedCmd; // 上次入队的命令（变化检测用）
};
