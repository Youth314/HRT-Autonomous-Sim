控制器输出（δ_cmd, v_cmd）
        ↓
[执行器模型 ExecutorModel]
        ↓
轮子状态（δ, ω）
        ↓
[轮胎模型 TireModel]  ←（使用整车状态参与轮胎力计算）
        ↓
轮胎力（Fx, Fy）
        ↓
[力矩合成模型 ForceModel]
        ↓
整车等效 wrench（Fx, Fy, Mz）
        ↓
[积分器 Integrator]
        ↓
整车状态（x, y, z, roll, pitch, yaw, v, ω）

当前实现说明：
1. DynamicsModel 现在是门面（Facade），内部组合了 ForceModel + Integrator。
2. DefaultDynamicsModel = DefaultForceModel + DefaultIntegrator（手动积分）。
3. GazeboPhysicsDynamicsModel = DefaultForceModel + GazeboPhysicsIntegrator（Gazebo 物理引擎接管积分，插件侧负责施加 wrench 与状态回读）。
