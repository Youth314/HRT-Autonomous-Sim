#pragma once

#include <cstdint>
#include <string>

enum class RacecarState : std::uint8_t // 车辆状态
{
    UNLOADED = 0,       // 未加载：初始状态，等待模型加载
    INITIALIZING = 1,   // 初始化中：正在进行系统检查和准备，包括加载车辆位姿到起点，重置计时器等
    READY = 2,          // 准备就绪：系统准备完成，等待开始指令
    DRIVING = 3,        // 正在驾驶：车辆正在行驶中
    COMPLETED = 4,      // 完赛：正常完成赛项
    EBS = 5,            // 紧急制动：正在执行紧急制动
};

inline std::string ToString(RacecarState state)
{
    switch (state)
    {
        case RacecarState::UNLOADED:
            return "UNLOADED";
        case RacecarState::INITIALIZING:
            return "INITIALIZING";
        case RacecarState::READY:
            return "READY";
        case RacecarState::DRIVING:
            return "DRIVING";
        case RacecarState::COMPLETED:
            return "COMPLETED";
        case RacecarState::EBS:
            return "EBS";
        default:
            return "UNKNOWN";
    }
}

enum class RacecarEvent : std::uint8_t // 车辆事件
{
    LOADED = 0,         // 加载事件：模型加载完成（从 UNLOADED 到 LOADED）
    INITIALIZED = 1,    // 初始化完成事件：触发准备就绪状态（从 INITIALIZING 到 READY）
    START = 2,          // 开始事件：触发车辆开始行驶（从 READY 到 DRIVING）
    COMPLETE = 3,       // 完成事件：触发完赛状态（从 DRIVING 到 COMPLETED）
    EBS_TRIGGERED = 4,  // 紧急制动事件：触发紧急制动状态（从 DRIVING 到 EBS）
    RESET = 5,          // 重置事件：触发重置状态（从 EBS 或 COMPLETED 到 INITIALIZING）
};

inline std::string ToString(RacecarEvent event)
{
    switch (event)
    {
        case RacecarEvent::LOADED:
            return "LOADED";
        case RacecarEvent::INITIALIZED:
            return "INITIALIZED";
        case RacecarEvent::START:
            return "START";
        case RacecarEvent::COMPLETE:
            return "COMPLETE";
        case RacecarEvent::EBS_TRIGGERED:
            return "EBS_TRIGGERED";
        case RacecarEvent::RESET:
            return "RESET";
        default:
            return "UNKNOWN";
    }
}
