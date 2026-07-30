#pragma once

#include "hps_gazebo/racecar/RacecarData.hpp"
#include "hps_gazebo/racecar/control/IRacecarController.h"
#include "hps_gazebo/racecar/control/VehicleModel.hpp"

#include <deque>
#include <memory>
#include <mutex>
#include <utility>

// 控制器：负责与模型无关的编排杂务，具体车辆行为全部委托给单一 VehicleModel。
// 职责：
// 1. 控制命令的线程安全接收与快照；
// 2. 命令延迟线（基于仿真时间的零阶保持，模拟链路传输时延，分辨率为外层步长）；
// 3. 调用模型推进状态，并缓存调试快照；
// 4. 通过回调把最新位姿写回仿真层。
// 使用说明：
// 1. 先通过 Init 初始化，传入车辆参数、初始位姿和轮状态等
// 2. 再通过 SetVehicleModel 设置整车模型
// 3. 每帧调用 Update，传入时间步长，计算状态更新并通过回调写回位姿
// 4. 在控制指令回调时调用 SetControlCmd 设置最新的控制指令
// 5. 可以随时调用 Reset 重置位姿
// 6. 可选：通过 SetCommandDelay 设置命令延迟（秒），默认 0 表示无延迟
class RacecarController : public IRacecarController
{
public:
    // 初始化，包括传入车辆参数，初始位姿，四轮状态等
    void Init(const RacecarParams params, const RacecarDynamics initialDynamics, const RacecarWheel initialWheelState = {}) override;

    // 重置（位姿）
    void Reset(const RacecarDynamics &initialDynamics, const RacecarWheel &initialWheelState = {}) override;

    // 设置整车模型
    void SetVehicleModel(std::unique_ptr<VehicleModel> model);
    // 设置命令延迟（秒），负值钳到 0（即无延迟）
    void SetCommandDelay(double delay);
    // 注入位姿写回回调（一次注册，多次复用）
    void SetPoseWritebackFunc(const SetPoseFunc &setPoseFunc) override;

    // 设置控制指令（控制命令回调时调用此函数）
    void SetControlCmd(const ControlCommand &cmd) override;

    // 每帧调用，计算状态更新并按已注册回调写回位姿
    void Update(double dt) override;

    // 获取最近一次 Update 生成的调试快照（只读）
    const RacecarDebugSnapshot &GetLastStepSnapshot() const override;

private:
    // 推进延迟线并取出当前生效命令（零阶保持）
    ControlCommand ResolveDelayedCommand(const ControlCommand &rawCmd, double dt);
    // 重置命令延迟线：清空历史并以零命令播种，
    // 复位后 commandDelay 秒内生效命令保持为零（与 Reset 清空命令的语义一致）
    void ResetCommandDelayLine();

    bool initialized = false;

    RacecarParams params; // 车辆参数

    RacecarDynamics initialDynamics; // 最近一次 Reset 的初始状态（供之后装配的模型同步）
    RacecarWheel initialWheelState; // 最近一次 Reset 的初始轮状态
    RacecarDebugSnapshot lastStepSnapshot; // 最近一步的完整快照（用于调试输出）

    ControlCommand controlCmd; // 上层控制指令
    std::mutex controlCmdMutex;

    std::unique_ptr<VehicleModel> vehicleModel; // 整车模型
    SetPoseFunc setPoseWritebackFunc; // 位姿写回回调（由仿真层注入）

    // 命令延迟线（原 ExecutorModel 基类的模板方法逻辑，语义不变）
    double commandDelay = 0.0; // 命令延迟时长（秒）
    double commandSimTime = 0.0; // 延迟线使用的仿真时间（dt 累加）
    std::deque<std::pair<double, ControlCommand>> commandHistory; // 命令变化点队列（入队时刻, 命令）
    ControlCommand lastPushedCmd; // 上次入队的命令（变化检测用）
};
