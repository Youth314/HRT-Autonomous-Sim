#pragma once

#include "has_gazebo/racecar/datastruct/RacecarCommand.hpp"
#include "has_gazebo/racecar/datastruct/RacecarDynamics.hpp"
#include "has_gazebo/racecar/datastruct/RacecarWheel.hpp"

// 单帧调试快照，用于把控制链内部的关键中间量统一导出到 CSV。
// 这份数据面向“回放同一输入后比较新老仿真差异”的场景，因此强调：
// 1. 与控制链阶段一一对应；
// 2. 易于展开成扁平 CSV；
// 3. 不依赖额外 ROS / Gazebo 消息定义。
struct RacecarDebugSnapshot
{
    double dt = 0.0;              // 本次积分使用的时间步长
    ControlCommand command;       // 控制命令快照（进入执行器前）
    RacecarWheel wheel_state;     // 执行器模型输出的轮状态
    RacecarTire tire_forces;      // 轮胎模型输出的四轮力
    RacecarDynamics dynamics;     // 动力学模型积分后的整车状态
};
