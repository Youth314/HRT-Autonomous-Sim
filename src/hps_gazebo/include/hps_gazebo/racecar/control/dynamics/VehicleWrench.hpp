#pragma once

// 统一的整车等效力/力矩描述。
// 约定：该 wrench 在世界坐标系中表达，用于连接 ForceModel 与 Integrator。
struct VehicleWrench
{
    double force_x = 0.0;
    double force_y = 0.0;
    double force_z = 0.0;
    double torque_x = 0.0;
    double torque_y = 0.0;
    double torque_z = 0.0;
};

