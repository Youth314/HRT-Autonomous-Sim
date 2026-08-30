# has_gazebo

`has_gazebo` 负责承载 HAS 仿真侧的 Gazebo / Ignition 插件实现。当前包中与 `racecar` 直接相关、且影响控制仿真的核心内容主要有两类：

- `RacecarCorePlugin`
  负责接收控制命令、维护车辆状态机、组织控制器计算，并把结果写回 Gazebo 实体位姿。
- `OdomPubPlugin`
  负责把 Gazebo 中车辆当前位姿发布到仿真话题，供 ROS 侧桥接和下游模块使用。

从当前实现看，这套仿真并没有依赖 Gazebo 原生关节动力学去驱动车轮，而是采用了“插件内自行维护车辆状态并直接写回模型 Pose”的方案。因此它本质上是一套运行在 Gazebo 插件中的自定义车辆运动学 / 动力学仿真框架。

## 1. 包内与 racecar 相关的文件

### 插件入口

- `src/racecar/RacecarCorePlugin.cpp`
- `include/has_gazebo/racecar/RacecarCorePlugin.h`
- `src/racecar/topics/OdomPubPlugin.cpp`
- `include/has_gazebo/racecar/topics/OdomPubPlugin.h`

### 控制仿真框架

- `src/racecar/control/RacecarController.cpp`
- `include/has_gazebo/racecar/control/RacecarController.h`

### 数据结构

- `include/has_gazebo/racecar/datastruct/RacecarCommand.hpp`
- `include/has_gazebo/racecar/datastruct/RacecarDynamics.hpp`
- `include/has_gazebo/racecar/datastruct/RacecarWheel.hpp`
- `include/has_gazebo/racecar/datastruct/RacecarParams.hpp`

### 可插拔模型接口与默认实现

- 执行器模型
  - `include/has_gazebo/racecar/control/executors/ExecutorModel.hpp`
  - `include/has_gazebo/racecar/control/executors/models/BicycleExecutorModel.hpp`
  - `include/has_gazebo/racecar/control/executors/models/ArchermannExecutorModel.hpp`
- 轮胎模型
  - `include/has_gazebo/racecar/control/tires/TireModel.hpp`
  - `include/has_gazebo/racecar/control/tires/models/DefaultTireModel.hpp`
- 动力学模型
  - `include/has_gazebo/racecar/control/dynamics/DynamicsModel.hpp`
  - `include/has_gazebo/racecar/control/dynamics/VehicleWrench.hpp`
  - `include/has_gazebo/racecar/control/dynamics/forces/ForceModel.hpp`
  - `include/has_gazebo/racecar/control/dynamics/forces/models/DefaultForceModel.hpp`
  - `include/has_gazebo/racecar/control/dynamics/integrators/Integrator.hpp`
  - `include/has_gazebo/racecar/control/dynamics/integrators/models/DefaultIntegrator.hpp`
  - `include/has_gazebo/racecar/control/dynamics/integrators/models/GazeboPhysicsIntegrator.hpp`
  - `include/has_gazebo/racecar/control/dynamics/models/DefaultDynamicsModel.hpp`
  - `include/has_gazebo/racecar/control/dynamics/models/GazeboPhysicsDynamicsModel.hpp`

### 模型挂载位置

- `src/has_description/models/racecar/model.sdf`

## 2. 整体架构设计

当前 `racecar` 仿真链路可以概括为：

```text
ROS 控制命令 /command
        ↓
has_core::AlgoSimBridgeNode
        ↓
ROS 话题 /algo/cmd
        ↓
ros_gz_bridge
        ↓
Gazebo transport /algo/cmd
        ↓
RacecarCorePlugin::OnCmdMsg()
        ↓
RacecarController::SetControlCmd()
        ↓
ExecutorModel::Step()
        ↓
RacecarWheel
        ↓
TireModel::Step()
        ↓
RacecarTire
        ↓
ForceModel::Compute()
        ↓
VehicleWrench
        ↓
Integrator::Integrate()
        ↓
RacecarDynamics
        ↓
RacecarCorePlugin::SetPose() / 物理状态回读
        ↓
Gazebo 模型 Pose 组件
        ↓
OdomPubPlugin
        ↓
Gazebo transport /sim/current_pose
        ↓
ros_gz_bridge
        ↓
ROS /sim/current_pose
        ↓
has_core::CurrentPosePubNode
        ↓
ROS /current_pose
```

这说明整个控制仿真框架可以分成四层：

1. `Gazebo 插件调度层`
   由 `RacecarCorePlugin` 和 `OdomPubPlugin` 组成，负责和仿真引擎交互。
2. `控制组织层`
   由 `RacecarController` 组成，负责按固定顺序驱动各模型。
3. `模型层`
   由 `ExecutorModel`、`TireModel`、`DynamicsModel` 组成，其中 `DynamicsModel` 作为门面，内部再组合 `ForceModel + Integrator`。
4. `数据层`
   由 `ControlCommand`、`RacecarWheel`、`RacecarTire`、`RacecarDynamics`、`RacecarParams` 组成，作为各层之间的统一数据协议。

## 3. RacecarCorePlugin 的职责

`RacecarCorePlugin` 是 racecar 仿真的主入口，它同时承担了以下职责：

### 3.1 Gazebo 生命周期挂接

该插件实现了：

- `gz::sim::ISystemConfigure`
- `gz::sim::ISystemPreUpdate`

其中：

- `Configure(...)`
  - 保存模型句柄和 SDF 配置。
  - 从环境变量 `HAS_CONFIG_DIR` 读取 `launch.yaml`。
  - 初始化 Gazebo transport 通信。
  - 读取车辆起始位姿。
  - 初始化内部状态机为 `UNLOADED`，并立即发布 `LOADED` 事件。
- `PreUpdate(...)`
  - 在每个仿真步进入时执行。
  - 若仿真暂停则直接返回。
  - 根据当前车辆状态调用不同处理逻辑。

### 3.2 状态机执行器

插件内部定义了两个枚举：

- `RacecarState`
  - `UNLOADED`
  - `INITIALIZING`
  - `READY`
  - `DRIVING`
  - `COMPLETED`
  - `EBS`
- `RacecarEvent`
  - `LOADED`
  - `INITIALIZED`
  - `START`
  - `COMPLETE`
  - `EBS_TRIGGERED`
  - `RESET`

状态机的实际“决策逻辑”不在本插件内，而是在 ROS 侧的 `RacecarStateNode` / `RacecarStateMachine` 中；本插件的职责是：

- 订阅当前状态 `/core/racecar_state`
- 执行该状态下对应的仿真动作
- 必要时向外发布事件 `/sim/racecar_event`

也就是说，这里采用的是：

- `状态决策在 ROS core 层`
- `状态执行在 Gazebo 插件层`

### 3.3 transport 通信

插件当前使用 Gazebo transport，而不是直接使用 ROS API。

话题接口如下：

- 订阅 `/core/racecar_state`
  - 类型：`gz::msgs::StringMsg`
  - 作用：接收 ROS core 侧桥接过来的车辆状态。
- 订阅 `/algo/cmd`
  - 类型：`gz::msgs::Twist`
  - 作用：接收算法输出的控制命令。
- 发布 `/sim/racecar_event`
  - 类型：`gz::msgs::StringMsg`
  - 作用：向 ROS core 侧上报仿真事件。

### 3.4 控制器实例管理

`RacecarCorePlugin` 通过 `InitializeController(...)` 完成控制器初始化：

1. 从 SDF 读取车辆参数。
2. 创建 `RacecarController`。
3. 注入执行器模型 `ExecutorModel`。
4. 注入轮胎模型 `TireModel`。
5. 重置到初始状态。
6. 注入动力学模型 `DynamicsModel`。

这里的设计意图很明确：

- 插件不直接实现具体控制 / 轮胎 / 动力学算法。
- 插件只负责从配置选择模型并进行装配。
- 真正的仿真计算逻辑被下沉到了 `RacecarController` 和各个模型类中。

### 3.5 直接写回模型 Pose

当前车辆运动结果最终通过 `SetPose(...)` 写回：

- `gz::sim::components::Pose`
- `ComponentState::OneTimeChange`

这说明当前 `racecar` 运动并不是通过：

- 关节扭矩
- 车轮转速驱动
- 约束求解

来交给 Gazebo 物理引擎积分，而是：

- 在插件内部算出下一时刻车辆状态
- 直接设置模型位姿

这也是理解当前架构的关键点。车轮 link、碰撞体和外观 mesh 仍然存在，但控制仿真的核心状态推进是“插件自积分 + Pose 写回”。

## 4. RacecarController 的职责

`RacecarController` 是整个控制仿真的中枢调度器，但它本身不实现具体模型，只负责：

- 管理共享状态
- 缓存最新控制命令
- 维护模型装配关系
- 每帧按顺序调用模型

其调用顺序固定为：

```text
ControlCommand
  -> ExecutorModel
  -> RacecarWheel
  -> TireModel
  -> RacecarTire
  -> DynamicsModel
  -> RacecarDynamics
  -> setPoseFunc
```

`RacecarController::Update(double dt)` 的流程是：

1. 线程安全地读取控制命令快照。
2. 用执行器模型计算新的轮状态。
3. 用轮胎模型根据轮状态和整车状态计算轮胎力。
4. 用动力学门面模型推进新的整车状态（内部：`ForceModel -> Integrator`）。
5. 通过一次性注入的位姿写回函数把新的 `RacecarDynamics` 写回仿真层（非物理模式）；物理模式下由积分器从 Gazebo 回读状态。

### 4.1 控制器的数据职责

控制器内部维护的数据有：

- `RacecarParams params`
  整车参数。
- `RacecarDynamics dynamics`
  当前整车状态。
- `RacecarWheel wheelState`
  当前四轮状态。
- `RacecarTire tireForces`
  当前四轮受力。
- `ControlCommand controlCmd`
  最新控制命令。

这几个结构共同构成了各模型之间的数据通道。

### 4.3 Debug Snapshot

当前版本已经在控制链中加入了 `RacecarDebugSnapshot` 调试快照机制：

- 定义位置：
  - `include/has_gazebo/racecar/datastruct/DebugSnapshot.hpp`
- 产出位置：
  - `RacecarController::Update(...)`
- 落盘位置：
  - `RacecarCorePlugin::WriteDebugSnapshot(...)`

这套机制的设计目标是：

- 不改变现有控制链分层；
- 不引入新的 ROS / Gazebo 消息定义；
- 直接导出最适合对比和画图的 CSV 数据。

控制器在每次 `Update(...)` 结束时生成一帧统一快照，其中包含：

- `dt`
- `ControlCommand`
- `RacecarWheel`
- `RacecarTire`
- `RacecarDynamics`

然后由 `RacecarCorePlugin` 在 `OnDriving(...)` 的更新流程里接收该快照并写入 CSV。

这一点很重要，因为它意味着：

- 每一行 CSV 都对应“完整走完一轮控制仿真链”的结果；
- 可以直接用于定位误差是从命令、执行器、轮胎还是动力学阶段开始出现的。

### 4.2 线程安全

当前只有控制命令 `controlCmd` 使用独立互斥锁保护；`RacecarCorePlugin` 外层则使用另一个 `controllerMutex_` 包围控制器访问。

因此现状是：

- transport 回调 `OnCmdMsg()` 会写控制命令。
- `PreUpdate()` 中的 `OnDriving()` 会推进控制器。
- 两者通过互斥锁避免竞态。

这套方案在目前规模下是够用的，但锁粒度偏粗，后续如果增加更多传感器或控制输入，可能需要进一步拆分同步策略。

## 5. 数据结构设计

### 5.1 ControlCommand

定义于 `datastruct/RacecarCommand.hpp`。

字段：

- `linear_velocity`
  线速度指令，单位 `m/s`
- `steering_angle`
  转向角指令，单位 `rad`

注意：`RacecarCorePlugin::OnCmdMsg()` 当前会把 `gz::msgs::Twist.angular.z` 当作角度制输入，并乘以 `M_PI / 180.0` 转成弧度。因此 Gazebo 插件实际假定上游 `/algo/cmd.angular.z` 为“角度值”而不是标准 SI 弧度值。

### 5.2 RacecarParams

定义于 `datastruct/RacecarParams.hpp`。

主要包含：

- 几何参数
  - 前后轴到质心距离
  - 轮距
  - 轮半径
- 整车惯性参数
  - 质量
  - 偏航转动惯量
  - 质心高度
- 执行器限制
  - 最大转向角
  - 最大转向角速度
  - 最大轮速
  - 最大轮加速度
- 气动参数
  - 阻力系数
  - 下压力系数
- 轮胎模型参数
  - Pacejka `B/C/D/E`

这些参数由 `model.sdf` 中的插件字段注入。

### 5.3 RacecarWheel / RacecarTire / RacecarDynamics

- `RacecarWheel`
  表示四个车轮当前的转向角和轮速。
- `RacecarTire`
  表示四个车轮的纵向力和横向力。
- `RacecarDynamics`
  表示整车状态，包括：
  - 全局位置 `x/y/z`
  - 欧拉角 `roll/pitch/yaw`
  - 全局线速度 `x_vel/y_vel/z_vel`
  - 角速度 `roll_rate/pitch_rate/yaw_rate`

可以把它们理解为该仿真框架的“中间语言”。

## 6. 三层模型的接口设计

当前控制仿真框架把模型分成三层主接口，并在动力学层进一步拆成两个子模型接口。

## 6.1 执行器模型 ExecutorModel

职责：

- 把上层抽象控制命令转成底层轮状态。

输入：

- `RacecarParams`
- `ControlCommand`
- 当前 `RacecarWheel`

输出：

- 更新后的 `RacecarWheel`

标准接口：

- `SetParams(const RacecarParams&)`
- `SetControlCmd(const ControlCommand&)`
- `SetWheelState(const RacecarWheel&)`
- `const RacecarWheel& GetWheelState() const`
- `virtual void Step(double dt)`

当前实现有两个：

- `BicycleExecutorModel`
  - 前轮同角转向。
  - 四轮同轮速。
  - 按目标线速度换算轮速。
  - 施加转向角速度限幅和轮速加速度限幅。
- `ArchermannExecutorModel`
  - 根据 Ackermann 几何把平均转角拆成左右前轮不同转角。
  - 四轮同轮速。
  - 同样施加限幅。

说明：

- 这里的“执行器模型”本质上更像“控制指令整形器 + 轮状态生成器”。
- 它还没有显式建模电机、电调、转向机构、传动系迟滞等真实执行器动力学。

## 6.2 轮胎模型 TireModel

职责：

- 根据轮状态和整车状态估计每个车轮的纵向 / 横向轮胎力。

输入：

- `RacecarParams`
- `RacecarWheel`
- `RacecarDynamics`

输出：

- `RacecarTire`

标准接口：

- `SetParams(const RacecarParams&)`
- `SetWheelState(const RacecarWheel&)`
- `SetDynamics(const RacecarDynamics&)`
- `const RacecarTire& GetTireForces() const`
- `virtual void Step(double dt)`

默认实现 `DefaultTireModel` 的主要特点：

- 使用 Pacejka Magic Formula 风格的附着系数近似。
- 分别计算每个轮的滑移角和滑移率。
- 根据前后轴载荷比例和简化侧向载荷转移计算法向载荷。
- 对纵横向合力施加摩擦圆限幅。

当前实现中已考虑：

- 车体坐标系下速度分解
- 偏航角速度引起的前后轴速度差
- 侧向载荷转移
- 下压力
- 低速保护

但尚未完整实现：

- 明确的纵向载荷转移
- 更精细的左右轮局部速度差建模
- 轮胎饱和后的热衰减 / 瞬态松弛长度

## 6.3 动力学门面 DynamicsModel

职责：

- 对上层保持统一接口；
- 内部按固定顺序组合：
  - `ForceModel`：轮胎力/轮状态 -> 整车等效 `VehicleWrench`
  - `Integrator`：`VehicleWrench + dt + state` -> 下一时刻整车状态

输入：

- `RacecarParams`
- `RacecarWheel`
- `RacecarTire`
- 当前 `RacecarDynamics`

输出：

- 更新后的 `RacecarDynamics`

标准接口：

- `SetParams(const RacecarParams&)`
- `SetTireForces(const RacecarTire&)`
- `SetWheelState(const RacecarWheel&)`
- `SetDynamics(const RacecarDynamics&)`
- `const RacecarDynamics& GetDynamics() const`
- `virtual void Step(double dt)`

当前默认与物理两种门面实现分别为：

- `DefaultDynamicsModel = DefaultForceModel + DefaultIntegrator`
- `GazeboPhysicsDynamicsModel = DefaultForceModel + GazeboPhysicsIntegrator`

其中：

- `DefaultIntegrator` 使用平面刚体 + 显式欧拉推进；
- `GazeboPhysicsIntegrator` 把 `VehicleWrench` 下发给 Gazebo 物理引擎并回读真实状态。

## 6.4 力矩合成模型 ForceModel

职责：

- 将四轮轮胎力与轮转角合成为整车等效 `VehicleWrench`。

默认实现 `DefaultForceModel` 的主要特点：

- 在车体坐标系汇总四轮力与偏航力矩；
- 加入纵向气动阻力；
- 转换为世界系 `VehicleWrench` 输出给积分器。

## 6.5 积分器 Integrator

职责：

- 接收 `VehicleWrench` 并推进 `RacecarDynamics`。

当前实现：

- `DefaultIntegrator`：内部积分（插件自积分路径）。
- `GazeboPhysicsIntegrator`：Gazebo 物理引擎接管积分（施力 + 状态回读路径）。

## 7. 状态机与控制时序

`RacecarCorePlugin` 在不同状态下的行为如下：

### 7.1 UNLOADED

- 持续发布 `LOADED` 事件。
- 等待外部状态机把状态切到 `INITIALIZING`。

### 7.2 INITIALIZING

- 初始化控制器。
- 读取初始位姿。
- 调用 `controller->Reset(...)`。
- 清空控制命令。
- 把车辆位姿重置到起点。
- 将 `lastSimTime` 清空。
- 发布 `INITIALIZED` 事件。

### 7.3 READY

- 当前不推进车辆。
- 相当于待命状态。

### 7.4 DRIVING

- 根据 `info.simTime` 计算 `dt`。
- 若 `dt <= 0` 或过大则跳过本次更新。
- 调用 `controller->Update(...)` 推进一帧。
- 根据当前积分器类型：
  - 非物理模式通过回调写回 Gazebo Pose；
  - 物理模式由 Gazebo 积分并回读状态。

### 7.5 COMPLETED / EBS

- 当前版本中只保留状态分支，没有额外控制动作。
- 如果未来要实现完赛停车、EBS 制动、熄火等行为，这两个分支就是扩展点。

## 8. 外部接口

## 8.1 Gazebo transport 接口

### 输入

- `/algo/cmd`
  - 类型：`gz::msgs::Twist`
  - 语义：
    - `linear.x` 表示期望线速度 `m/s`
    - `angular.z` 当前实现按“角度制方向盘 / 前轮目标角”处理，插件内部再转弧度
- `/core/racecar_state`
  - 类型：`gz::msgs::StringMsg`
  - 语义：车辆状态机当前状态

### 输出

- `/sim/racecar_event`
  - 类型：`gz::msgs::StringMsg`
  - 语义：仿真事件
- `/sim/current_pose`
  - 类型：`gz::msgs::Odometry`
  - 语义：当前车辆位姿

## 8.3 Debug Snapshot CSV 接口

除了运行时 transport / ROS 话题之外，`RacecarCorePlugin` 当前还支持一个离线调试接口：CSV debug snapshot。

它不是对外通信接口，而是运行时在本地生成的调试文件，主要用于：

- 对同一输入 trace 比较新老仿真输出；
- 排查误差首先出现在控制链的哪一层；
- 离线画图分析 `cmd / wheel / tire / dynamics` 的演化过程。

### 启用方式

在 `src/has_description/models/racecar/model.sdf` 的 `RacecarCorePlugin` 段中配置：

```xml
<debug_snapshot_enabled>true</debug_snapshot_enabled>
<debug_snapshot_output_dir>./debug_snapshots</debug_snapshot_output_dir>
<debug_snapshot_output_name></debug_snapshot_output_name>
<debug_snapshot_decimation>1</debug_snapshot_decimation>
<debug_snapshot_max_rows>200000</debug_snapshot_max_rows>
<debug_snapshot_max_file_size_mb>200</debug_snapshot_max_file_size_mb>
<debug_snapshot_flush_every_step>true</debug_snapshot_flush_every_step>
```

参数说明：

- `debug_snapshot_enabled`
  是否启用 CSV 调试快照，默认 `false`
- `debug_snapshot_output_dir`
  输出目录；相对路径时相对于环境变量 `HAS_LOG_DIR` 解析，默认 `./debug_snapshots`
- `debug_snapshot_output_name`
  输出文件名；为空时自动生成 `racecar_debug_<timestamp>.csv`
- `debug_snapshot_decimation`
  抽样倍率；`1` 表示每个仿真步都记录，`10` 表示每 10 步记录一次
- `debug_snapshot_max_rows`
  最大记录行数；到达后自动停止继续写 CSV
- `debug_snapshot_max_file_size_mb`
  最大文件大小，单位 MB；到达后自动停止继续写 CSV
- `debug_snapshot_flush_every_step`
  是否每次写入后立即 flush；开启时更适合实时观察，但会增加 I/O 开销

### 默认输出位置

第一版默认输出到当前运行目录下的：

```text
./debug_snapshots/
```

实际解析规则为：

- 如果 `debug_snapshot_output_dir` 是绝对路径，则直接使用该路径；
- 如果是相对路径，则挂到 `HAS_LOG_DIR` 根目录下。

例如默认配置下，常见位置会是：

```text
${HAS_LOG_DIR}/debug_snapshots/
```

为了避免长时间运行把存储空间写满，当前实现还带有两层自动保护：

- 行数上限：默认 `200000` 行
- 文件大小上限：默认 `200 MB`

达到任一限制后，插件会打印 warning，并自动停止继续写 snapshot CSV，但不会停止整个仿真。

### CSV 列定义

当前版本会输出下面这些列：

```text
sim_time,dt,racecar_state,
cmd_speed,cmd_steering,
wheel_fl_steer,wheel_fr_steer,wheel_rl_steer,wheel_rr_steer,
wheel_fl_speed,wheel_fr_speed,wheel_rl_speed,wheel_rr_speed,
tire_fl_fx,tire_fr_fx,tire_rl_fx,tire_rr_fx,
tire_fl_fy,tire_fr_fy,tire_rl_fy,tire_rr_fy,
x,y,z,yaw,x_vel,y_vel,yaw_rate
```

这些列大致对应控制链中的四个阶段：

- 输入命令：
  - `cmd_speed`
  - `cmd_steering`
- 执行器输出：
  - 各轮转角
  - 各轮轮速
- 轮胎模型输出：
  - 各轮纵向力 `Fx`
  - 各轮横向力 `Fy`
- 动力学输出：
  - 位姿
  - 平面速度
  - 偏航角速度

### 推荐用途

建议把 debug snapshot 和 `has_testing` 中的固定命令回放工具配合使用：

1. 使用 `command_replay_node` 回放固定输入 trace。
2. 打开 `debug_snapshot_enabled`。
3. 运行仿真，生成 snapshot CSV。
4. 对比：
   - 新仿真 snapshot
   - 老仿真 snapshot 或参考输出

这样可以更快判断差异首先出现在：

- 控制命令语义
- 执行器限幅
- 轮胎力计算
- 动力学积分

而不是只看最终轨迹偏差。

## 8.2 ROS 桥接接口

由 `src/has_core/config/ros_gz_bridge.yaml` 可知，相关桥接关系为：

- `/algo/cmd`
  - `geometry_msgs/msg/Twist` -> `gz.msgs.Twist`
- `/sim/current_pose`
  - `gz.msgs.Odometry` -> `nav_msgs/msg/Odometry`
- `/core/racecar_state`
  - `std_msgs/msg/String` -> `gz.msgs.StringMsg`
- `/sim/racecar_event`
  - `gz.msgs.StringMsg` -> `/core/racecar_event`

因此从系统角度看：

- 控制输入来自 ROS，但在仿真内部使用 Gazebo transport。
- 仿真结果先经 Gazebo transport 发布，再桥接回 ROS。

## 8.3 OdomPubPlugin

`OdomPubPlugin` 是一个独立插件，职责单一：

- 在 `Configure(...)` 中创建 transport publisher。
- 在 `PostUpdate(...)` 中按频率读取模型 Pose。
- 封装为 `gz::msgs::Odometry` 发布到 `/sim/current_pose`。

它当前发布的内容以位姿为主，显式设置了：

- header stamp
- frame_id=`sim`
- pose.position
- pose.orientation
- twist（基于相邻发布帧差分估速得到）

因此当前 `Odometry` 已包含速度字段，但其速度属于差分估计值，精度与发布频率和轨迹平滑度相关。

## 9. SDF 配置接口

`racecar` 模型在 `src/has_description/models/racecar/model.sdf` 中挂载了两个插件：

```xml
<plugin name='RacecarCorePlugin' filename='libracecar_core_plugin.so'>
  <executor_model>BicycleExecutorModel</executor_model>
  <tire_model>DefaultTireModel</tire_model>
  <dynamics_model>DefaultDynamicsModel</dynamics_model>
  ...
</plugin>

<plugin name='OdomPubPlugin' filename='libodom_pub_plugin.so'>
  <pub_rate_hz>200</pub_rate_hz>
</plugin>
```

`RacecarCorePlugin` 当前支持通过 SDF 注入的参数可以分成几类：

- 模型选择
  - `executor_model`
  - `tire_model`
  - `dynamics_model`
- 几何参数
  - `COG_to_front_axle`
  - `COG_to_rear_axle`
  - `track_width`
  - `wheel_radius`
- 整车参数
  - `mass`
  - `yaw_inertia`
  - `gravity`
  - `front_axle_load_ratio`
  - `height_COG`
- 执行器限制
  - `max_steering_angle`
  - `max_steering_angle_rate`
  - `max_steering_angle_acceleration`
  - `max_wheel_speed`
  - `max_wheel_acceleration`
- 轮胎参数
  - `tire_pacejka_b`
  - `tire_pacejka_c`
  - `tire_pacejka_d`
  - `tire_pacejka_e`
- 气动参数
  - `aero_drag_coeff`
  - `aero_downforce_coeff`

### 9.1 初始位姿来源

车辆初始位姿并不来自 SDF，而是来自环境变量 `HAS_CONFIG_DIR` 指向目录下的 `launch.yaml`：

- `track.start_pose.x`
- `track.start_pose.y`
- `track.start_pose.z`
- `track.start_pose.roll`
- `track.start_pose.pitch`
- `track.start_pose.yaw`

这意味着：

- `racecar` 的几何 / 动力学参数由 `model.sdf` 提供。
- `racecar` 的赛道起点由运行时配置文件 `launch.yaml` 提供。

这是一种“模型定义和任务配置分离”的设计。

## 10. 当前实现的关键特点

### 10.1 优点

- 层次清楚
  - 插件层、控制器层、模型层、数据层边界比较明确。
- 扩展点明确
  - 三类模型都提供了抽象接口，便于替换。
- 调试直观
  - 可以单独观察命令、轮状态、轮胎力、整车状态的链路。
- 与 ROS 解耦
  - 仿真内部基于 Gazebo transport，ROS 通过桥接接入。

### 10.2 当前边界

- 车辆状态支持两条路径：
  - 插件自积分后写 Pose（`DefaultIntegrator`）
  - Gazebo 物理引擎积分并回读状态（`GazeboPhysicsIntegrator`）
- 当前 `DefaultForceModel` 仍是“四轮力合成整车等效质点 wrench”的建模方式，尚未进入轮级物理求解。
- `DefaultDynamicsModel` 主要是平面 2D 推进模型。
- Debug snapshot 当前只支持本地 CSV 输出，不支持 ROS / Gazebo 话题实时可视化。
- `COMPLETED` / `EBS` 状态尚未实现实际制动或停车逻辑。
- 当前执行器模型更接近“理想目标跟踪 + 限幅器”，不是完整执行机构仿真。

## 11. 扩展方式

如果要扩展现有架构，推荐遵循当前框架已经建立好的边界：

### 11.1 新增执行器模型

步骤：

1. 继承 `ExecutorModel`。
2. 实现 `Step(double dt)`。
3. 在 `RacecarCorePlugin::InitializeController(...)` 中加入类型分发。
4. 在 `model.sdf` 中通过 `<executor_model>` 选择。

适用场景：

- 转向执行器滞后建模
- 电机 / 驱动器响应建模
- 前驱 / 后驱 / 四驱扭矩分配

### 11.2 新增轮胎模型

步骤：

1. 继承 `TireModel`。
2. 实现 `Step(double dt)`。
3. 在插件中加入类型分发。
4. 在 `model.sdf` 中配置 `<tire_model>`。

适用场景：

- 更真实的 Pacejka 参数组
- 轮胎温度与磨损
- 松弛长度 / 瞬态轮胎模型

### 11.3 新增动力学相关模型（推荐）

步骤：

1. 若修改力矩合成：继承 `ForceModel` 并实现 `Compute()`。
2. 若修改积分后端：继承 `Integrator` 并实现 `Integrate(...)`。
3. 通过新的 `DynamicsModel` 门面组合二者（或新增一个门面实现）。
4. 在插件中加入类型分发。
5. 在 `model.sdf` 中配置 `<dynamics_model>`。

适用场景：

- 更高保真单轨模型
- 双轨模型
- 含俯仰 / 横滚 / 悬架自由度的模型

## 12. 一个简化的“控制仿真接口理解”

如果只从接口角度理解当前系统，可以把它看成下面这个函数管线：

```text
state(t), cmd(t), params
    -> executor
    -> wheel_state(t+dt)
    -> tire
    -> tire_force(t+dt)
    -> force_model
    -> vehicle_wrench(t+dt)
    -> integrator
    -> state(t+dt)
    -> gazebo_pose / physics_state
```

其中：

- `state` 是 `RacecarDynamics`
- `cmd` 是 `ControlCommand`
- `params` 是 `RacecarParams`

这正是当前 `has_gazebo` 中 racecar 控制仿真的核心架构。
