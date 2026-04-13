#pragma once

#include <cstdint>
#include <iostream>
#include <functional>

namespace hps
{

class RacecarStateMachine
{
public:
    RacecarStateMachine() : current_state_(State::UNLOADED) {} // 初始状态为 UNLOADED;
    
    enum class State : std::uint8_t
    {
        UNLOADED = 0,       // 未加载：初始状态，等待模型加载
        INITIALIZING = 1,   // 初始化中：正在进行系统检查和准备，包括加载车辆位姿到起点，重置计时器等
        READY = 2,          // 准备就绪：系统准备完成，等待开始指令
        DRIVING = 3,        // 正在驾驶：车辆正在行驶中
        COMPLETED = 4,      // 完赛：正常完成赛项
        EBS = 5,            // 紧急制动：正在执行紧急制动
    };

    enum class Event : std::uint8_t
    {
        LOADED = 0,         // 加载事件：模型加载完成（从 UNLOADED 到 LOADED）
        INITIALIZED = 1,    // 初始化完成事件：触发准备就绪状态（从 INITIALIZING 到 READY）
        START = 2,          // 开始事件：触发车辆开始行驶（从 READY 到 DRIVING）
        COMPLETE = 3,       // 完成事件：触发完赛状态（从 DRIVING 到 COMPLETED）
        EBS_TRIGGERED = 4,  // 紧急制动事件：触发紧急制动状态（从 DRIVING 到 EBS）
        RESET = 5,          // 重置事件：触发重置状态（从 EBS 或 COMPLETED 或 DRIVING 到 INITIALIZING）
    };

    std::string StateToString(State state) const
    {
        switch(state)
        {
            case State::UNLOADED: return "UNLOADED";
            case State::INITIALIZING: return "INITIALIZING";
            case State::READY: return "READY";
            case State::DRIVING: return "DRIVING";
            case State::COMPLETED: return "COMPLETED";
            case State::EBS: return "EBS";
            default: return "UNKNOWN";
        }
    }

    State GetCurrentState() const { return current_state_; }

    void HandleEvent(Event event)
    {
        State prev_state_ = current_state_; // 记录上一个状态
        switch(current_state_)
        {
            case State::UNLOADED:
                if(event == Event::LOADED)
                {
                    // std::cout << "[UNLOADED] -> INITIALIZING\n";
                    current_state_ = State::INITIALIZING;
                    // 可以在这里调用加载函数，例如加载模型、资源等
                }
                break;

            case State::INITIALIZING:
                if(event == Event::INITIALIZED)
                {
                    // std::cout << "[INITIALIZING] -> READY\n";
                    current_state_ = State::READY;
                }
                break;

            case State::READY:
                if(event == Event::START)
                {
                    // std::cout << "[READY] -> DRIVING\n";
                    current_state_ = State::DRIVING;
                }
                break;

            case State::DRIVING:
                if(event == Event::COMPLETE)
                {
                    // std::cout << "[DRIVING] -> COMPLETED\n";
                    current_state_ = State::COMPLETED;
                }
                else if(event == Event::EBS_TRIGGERED)
                {
                    // std::cout << "[DRIVING] -> EBS (Emergency Brake Triggered!)\n";
                    current_state_ = State::EBS;
                }
                else if(event == Event::RESET)
                {
                    // std::cout << "[DRIVING] -> INITIALIZING (Resetting vehicle)\n";
                    current_state_ = State::INITIALIZING;
                }
                break;

            case State::COMPLETED:
            case State::EBS:
                if(event == Event::RESET)
                {
                    // std::cout << "[" << (current_state_ == State::COMPLETED ? "COMPLETED" : "EBS") 
                    //           << "] -> INITIALIZING (Resetting vehicle)\n";
                    current_state_ = State::INITIALIZING;
                    // 可以在这里调用重置函数，例如回位、重置计时器等
                }
                break;

            default:
                std::cerr << "Unhandled state!\n";
                break;
        }

        // 如果状态发生了变化，调用回调函数
        if(prev_state_ != current_state_)
        {
            state_change_callback_(current_state_);
        }
    }

    // 注册状态变化回调函数
    void RegisterStateChangeCallback(std::function<void(State)> callback)
    {
        state_change_callback_ = callback;
    }

private:
    State current_state_;
    std::function<void(State)> state_change_callback_ = [](State){};


};

} // namespace hps