控制链结构：

上层控制指令（δ_cmd, v_cmd）
        ↓
[RacecarController]（唯一具体控制器，负责与模型无关的编排杂务）
  - 控制命令的线程安全接收与快照
  - 命令延迟线（零阶保持，模拟链路传输时延，来自 launch.yaml 的 command_delay，默认 0）
  - 调试快照缓存、位姿写回回调
        ↓ Step(生效命令, dt)
[VehicleModel]（唯一多态接缝：一个实现 = 一种完整的车辆行为）
        ↓
整车状态（x, y, yaw, v, ω）→ 写回 Gazebo 位姿

当前实现说明：
1. VehicleModel 是控制链中唯一的模型接口。内部要不要分执行器/轮胎/
   动力学段落、要不要子步进、步长多细，都是各实现自己的私事。
2. PacejkaFourWheelModel（models/，header-only）：
   执行器段（转向/轮速限幅，可选 Ackermann 几何，由参数 ackermann_steering 开关）
   -> 轮胎段（Pacejka + 载荷转移 + 摩擦圆）
   -> 合力段（四轮力合成 wrench，含气动阻力、低速偏航阻尼）
   -> 积分段（平面刚体显式欧拉），内部以不超过 1ms 的子步推进。
3. NeuralModel（models/，.h + .cpp）：ghost_graph_v1 神经整车模型，
   构造时加载 bundle 并启动 Python 推理 sidecar，Step 每次调用推理一步；
   runtime 未就绪时退化为占位模式（保持状态不动）。
4. 模型选择：racecar.yaml 的 vehicle_model 字段。无参模型经
   RacecarModelFactory 注册表创建；NeuralModel 因需要 bundle 配置，
   由 RacecarCorePlugin 单独装配。新增无参模型时实现 VehicleModel
   并在工厂注册表加一行即可。
5. 命令延迟由 RacecarController 实现，分辨率为外层步长（当前 10ms），
   对所有模型统一生效。
6. 历史：2026-07 之前这里是 Executor -> Tire -> Dynamics(Force+Integrator)
   多层接口链路，另有 Gazebo 物理引擎积分路径（kinematic link 下无法工作）
   与独立的 neural 控制器分支，均已在重构中移除，可查 git 历史。
   reference.cpp 为 EUFS 动态自行车参考实现，留作后续简单自行车模型的参照。
