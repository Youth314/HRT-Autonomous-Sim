# has_gazebo 包综述（当前架构版，2026-09 重写）

> 本文档为 `has_gazebo` 包的**当前**架构综述（原 ProjectReview.md 描述 2026-07 之前的旧三层
> Executor→Tire→Dynamics 结构，已随重构过期，本版重写对齐现状）。
> 控制链更精简的说明见 `include/has_gazebo/racecar/control/README.md`，
> 完赛/EBS 与状态机设计见 `.agents/docs/design/vehicle-state-machine.md`。

`has_gazebo` 承载 HAS 仿真侧的 Gazebo / Ignition 插件实现，当前与 `racecar` 直接相关的核心
内容是：`RacecarCorePlugin`（接收控制命令、维护车辆状态机、组织控制器计算并写回位姿）、
`OdomPubPlugin`（位姿话题发布）、`ConeContactPlugin`（锥桶碰撞检测）。

> 本质：这套仿真不依赖 Gazebo 原生关节动力学驱动车轮，而是"插件内自行维护车辆状态并直接
> 写回模型 Pose"——即运行在 Gazebo 插件中的自定义车辆运动学/动力学仿真框架（"幽灵车"）。

## 1. 构建与依赖

三个共享库（Gazebo 插件），无独立可执行：

| 目标 | 源文件 |
|---|---|
| `odom_pub_plugin` | `src/racecar/topics/OdomPubPlugin.cpp` |
| `cone_contact_plugin` | `src/racecar/topics/ConeContactPlugin.cpp` |
| `racecar_core_plugin` | `src/racecar/RacecarCorePlugin.cpp` + `control/RacecarController.cpp` + `control/DebugSnapshotWriter.cpp` + `control/RacecarModelFactory.cpp` + `control/models/NeuralModel.cpp` |

外部依赖：`ament_cmake`、`yaml-cpp`、`ignition-gazebo6/plugin1/math6/common4`、
`has_core`（header-only 提供 TrackProvider / LaunchConfig）、`ament_index_cpp`。
package.xml 的 export 含 `gazebo_ros plugin_path=${prefix}/lib`。

## 2. 控制链架构（当前形态）

```text
上层控制指令（δ_cmd, v_cmd）
        ↓
RacecarController        唯一具体控制器，负责与模型无关的编排
  - 命令线程安全接收与快照
  - 命令延迟线（零阶保持，仿真时间累积，分辨率=外层步长 10ms）
  - 控制模式仲裁：kDrive（正常驾驶，走延迟线）/ kBrake（紧急制动，不过延迟线）
  - 调试快照缓存、位姿写回回调
        ↓ Step(生效命令, dt)
VehicleModel              唯一多态接缝：一个实现 = 一种完整车辆行为
        ↓
整车状态（x, y, yaw, v, ω）→ 写回 Gazebo Pose
```

要点：

1. `VehicleModel` 是控制链唯一的模型接口；内部是否分执行器/轮胎/动力学段落、
   是否子步进、步长多细，都是各实现自己的私事。
2. `RacecarController` 职责：命令接收与快照、命令延迟线（deque 变化点队列、
   `SetCommandDelay` 负值钳 0）、控制模式仲裁（`ControlMode.kBrake` 为紧急通道，
   `Brake(decel)` 幂等、目标速度恒 0、转向零阶保持最后驾驶转角；
   `ReleaseBrake`/`Reset` 回 kDrive）、每帧 `Update(dt)` 调模型 `Step` 并缓存
   `RacecarDebugSnapshot`、`SetPoseWritebackFunc` 位姿写回回调（仿真层注入，一次注册复用）。
   使用顺序：`Init(params, initialDynamics, initialWheelState)` → `SetVehicleModel` →
   每帧 `Update`；`SetControlCmd` 回调设指令，`Reset` 重置位姿并清制动。
3. 模型选择：`racecar.yaml` 的 `vehicle_model` 字段。无参模型（Pacejka）经
   `RacecarModelFactory` 注册表创建；需额外配置的模型（DynamicBicycle / Neural）由
   `RacecarCorePlugin` 单独装配。

## 3. 模型注册表与装配

### RacecarModelFactory

静态 `CreateVehicleModel(modelType)`：文件内静态注册表（`unordered_map<string, VehicleCreator>`），
当前仅注册 `"PacejkaFourWheelModel"`；未知类型 `ignwarn` 提示并回退 Pacejka。

### 单独装配的模型（不经工厂）

- `DynamicBicycleModel`：要求 `vehicle_model_config` 指向其自持 yaml
  （`has_description/config/vehicle_models/dynamic_bicycle.yaml`），缺配置时报错并回退工厂 Pacejka。
- `NeuralModel`：读 `racecar.yaml` 的 `neural_*` 参数构造 Options（无独立配置文件）。

## 4. 模型实现（control/models/）

| 模型 | 形态 | 说明 |
|---|---|---|
| `PacejkaFourWheelModel` | header-only（554 行） | 原 Executor→Tire→Force→Integrator 链路的合并版：执行器（转向/轮速限幅，可选 Ackermann 几何）→ 轮胎（Pacejka Magic Formula + 载荷转移 + 摩擦圆）→ 合力（四轮 wrench 合成 + 气动阻力 + 低速偏航阻尼）→ 积分（平面刚体显式欧拉）；车体系计算，内部子步保证显式积分稳定。配置见 `config/vehicle_models/pacejka_four_wheel.yaml`（几何除外，几何来自 racecar.yaml geometry 段驱动 xacro） |
| `DynamicBicycleModel` | header-only（481 行） | EUFS DynamicBicycle 单轨自行车"原汁原味"移植（源自 simulation_ros2-humble 的 eufs_sim/eufs_models）；公式、参数 decode、低速运动学混合修正（`_fKinCorrection`）、限幅逐字保留；参数完全自持于 `config/vehicle_models/dynamic_bicycle.yaml`（`SetParams` 空实现）；两处 HAS 接口适配：转向速率限幅搬进 Step 开头、纵向命令按 EUFS velocity 模式换算 acc。当前未注册进工厂，由 CorePlugin 经 `vehicle_model_config` 装配 |
| `NeuralModel` | .h + .cpp | ghost_graph_v1 神经整车模型：构造时解析 bundle、加载并校验 inference spec、启动持久化 Python 推理 sidecar；Step 维护（命令, 车体系速度）历史窗口经 sidecar 推理得下一步全局状态；runtime 未就绪退化为占位模式（保持状态不动）。Options：`{bundle_dir, model_path, config_path, python_executable=python3, history_length=10}`。研究性实现（效果不理想，归档见 `.agents/docs/archives/neural-model.md`） |

## 5. 数据结构（racecar/datastruct/，聚合于 RacecarData.hpp）

- `RacecarCommand.hpp`：`CommandMode{kDrive,kBrake}` + `ControlCommand{linear_velocity,
  steering_angle, brake_deceleration(仅 kBrake), mode}`
- `RacecarDynamics.hpp`：整车状态——位置(x,y,z)/姿态(roll,pitch,yaw)/线速度/角速度
- `RacecarParams.hpp`：车辆参数（质心到前后轴、轮距、轮半径、质量、yaw_inertia、执行器限幅、
  气动、Pacejka BCDE、载荷敏感度、ackermann 开关）；默认值仅 SDF 缺键兜底，
  真实取值来自 racecar.yaml→xacro→SDF
- `RacecarState.hpp`：六状态（UNLOADED/INITIALIZING/READY/DRIVING/COMPLETED/EBS）
  + 六事件（LOADED/INITIALIZED/START/COMPLETE/EBS_TRIGGERED/RESET）
- `RacecarWheel.hpp`：WheelState、四轮聚合、TireForce{RacecarTire}
- `DebugSnapshot.hpp`：RacecarDebugSnapshot{dt, command, wheel_state, tire_forces, dynamics}，
  面向"回放同一输入比较新老仿真"的扁平 CSV 导出

## 6. RacecarCorePlugin 职责

`gz::sim::System` + `ISystemConfigure` + `ISystemPreUpdate`：

1. **生命周期状态机**：六状态各有 On* 处理函数；订阅 `/core/racecar_state`（StringMsg）驱动
   状态迁移，发布 `/sim/racecar_event`。
2. **完赛/EBS 检测**（仅 DRIVING）：TrackProvider → 中线等弧长采样缓存（centerlinePoints_）；
   完赛 = 回绕计数达 `finish.lap_count`（GUI 可配，≤0 禁用，起点线 10m 半径防误判硬编码）；
   EBS = 偏离中线阈值 `ebs_off_track_threshold_m`（GUI 可配）+ 0.1s 防抖 + 12 m/s² 制动（硬编码）；
   发布 `/sim/racecar_lap`（Int32，回绕与复位时）。
3. **控制器装配**：读 launch.yaml（vehicle_state 节、初始动力学经 LoadInitialDynamics、
   命令延迟 GetCommandDelayFromLaunch、调试快照开关）→ InitializeController；
   OnCmdMsg 接收 Twist 命令；OnSetPoseMsg/ApplyPendingSetPose 支持外部设位姿（速度清零）。
4. **DebugSnapshotWriter** 写 CSV。
5. **位姿写回**：SetPose/SetPoseFromController 把动力学写回 Gazebo Pose 组件
   （幽灵车，不走物理引擎）。

## 7. topics 插件

- `ConeContactPlugin`（Configure + PreUpdate）：订阅 contact sensor 消息，按碰撞实体 ID→
  锥桶名映射判定、去重后发布 `/sim/cone_collision`；订阅 `/sim/racecar_event`，
  收到 INITIALIZED 请求重置；首个仿真步 BindConeEntities 按 TrackProvider 名单绑定锥桶并记录
  初始位姿（名单加载失败 = 检测停用）；ResetCones 把锥桶复位到初始位姿并清零碰撞统计；
  重置副作用统一在仿真主线程 PreUpdate 执行（详见 `.agents/docs/design/cone-collision-detection.md`）。
- `OdomPubPlugin`（Configure + PostUpdate）：默认 200Hz 读 Gazebo Pose 组件差分估速
  （lastPublishedPose_），发布 `/sim/odom`（gz.msgs.Odometry）。

## 8. 历史变迁（为什么现在长这样）

2026-07 重构之前，`has_gazebo` 是：

- `Executor -> Tire -> Dynamics(Force+Integrator)` 多层接口链路（executors/、tires/ 目录）
- 另有 Gazebo 物理引擎积分路径（在幽灵车位姿写回驱动下无法工作）
- 独立的 neural 控制器分支（controller_mode classic/neural-model 双模式）

三者在重构中均已移除（git 历史可查）：多层接口合并进 `VehicleModel` 单接口，
物理引擎路径放弃（位姿写回是架构固有行为），神经控制器并入 `NeuralModel` 整车模型。
`include/has_gazebo/racecar/control/reference.cpp` 为 EUFS 动态自行车参考实现，留作参照
（未编译，需要时参考其公式）。