控制链结构（2026-07 重构后）：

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
2. PacejkaFourWheelModel（models/）：原 Executor -> Tire -> Force -> Integrator
   三层链路的合并版，数学与合并前一致——
   执行器段（转向/轮速限幅，可选 Ackermann 几何，由参数 ackermann_steering 开关）
   -> 轮胎段（Pacejka + 载荷转移 + 摩擦圆）
   -> 合力段（四轮力合成 wrench，含气动阻力、低速偏航阻尼）
   -> 积分段（平面刚体显式欧拉），内部以不超过 1ms 的子步推进。
3. 模型通过 RacecarModelFactory 按 racecar.yaml 的 vehicle_model 字段创建，
   新增模型时实现 VehicleModel 并在工厂注册表加一行即可。
4. 命令延迟由 RacecarController 实现（原 ExecutorModel 基类模板方法上收），
   分辨率为外层步长（当前 10ms）。
5. neural-model 模式仍走独立的 NeuralModelController（IRacecarController 的
   另一实现），后续计划将其瘦身为一个 VehicleModel 并删除 IRacecarController。
6. 旧的三层实现（executors/、tires/、dynamics/ 子树）已不再被引用，
   保留在磁盘上仅供本轮验证对照，验证通过后将整体删除；
   Gazebo 物理积分路径（GazeboPhysicsDynamicsModel/Integrator 及插件的
   wrench 施加/回读）已随本次重构移除——当前所有 link 为 kinematic，
   该路径物理上无法工作，如需找回可查 git 历史。
