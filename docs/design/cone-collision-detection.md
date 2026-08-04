# 设计决策：车-锥桶碰撞检测

- 状态：已实施（2026-07）
- 相关代码：`hps_gazebo/ConeContactPlugin`、`hps_description/models/cones/*`、`racecar.sdf.xacro` 的 `body_collision` 与 `cone_contact_sensor`、`base.sdf.xacro` 的 contact-system、`ros_gz_bridge.yaml` 的 `/sim/cone_collision`

## 背景与需求

需要检测车辆与锥桶的碰撞，每个锥桶仅统计一次，以 Gazebo 话题发布并桥接为 ROS 2 话题（`/sim/cone_collision`，`std_msgs/String`，内容为锥桶模型名）。要求使用 Gazebo 原生 contact sensor。

## 约束推导链（为什么方案长成现在这样）

以下每一条都经过实测确认，是理解当前实现的关键：

1. **车辆是 static 模型**（`racecar.yaml` 的 `racecar.static`），由控制器（`DefaultDynamicsModel`）自积分动力学后每步直接设位姿（`WorldPoseCmd`）。物理引擎无法阻挡它的运动——"车穿过锥桶"是该架构的固有行为，不是 bug。
2. **static-static 接触不会被物理引擎计算**（实测：static 锥桶与 static 车重叠时 contact sensor 无任何输出）。因此锥桶**必须是非 static（动态体）**，否则检测链路完全失效。
3. **Fortress 不支持 `collide_without_contact`**（该特性仅存在于 Gazebo classic，未移植到 gz-physics/DART），无法实现"只检测、无力反馈"的幽灵碰撞体。
4. **常规动态锥桶代价不可接受**：196 个带重力的动态锥桶持续压在地面上，DART 每步需求解 196 个持久接触，实测 RTF（real_time_factor，实时率）跌至 **0.095**，整个仿真慢约 10 倍。
5. **Fortress 忽略 `<sensor><topic>` 覆盖**：contact sensor 实际发布在 scoped 默认路径（`/world/<world>/model/<model>/link/chassis/sensor/cone_contact_sensor/contact`），自定义话题名不生效。

## 备选方案

- **几何相交检测**（早期 `WorldCorePlugin` 思路，`base.sdf.xacro` 中有注释遗迹）：插件每步用包围球/OBB 判定相交，零物理开销。因需求明确要求原生 contact sensor 而放弃，其配套的运行时可视化工具类 `Visual.hpp` 已随之删除（可从 git 历史找回）。
- **轻质可撞飞锥桶**（真实 FSD 行为）：受约束 1（static 车推不动也挡不住）与约束 4（RTF）双重否决。

## 最终方案

锥桶做成"**名义动态、行为静止**"的检测体（4 个 `model.sdf` 统一处理）：

- `<static>false</static>` —— 满足约束 2（可被检测）
- `<gravity>false</gravity>` + 碰撞圆柱底部抬高 1 cm —— 与地面零接触，消除约束 4 的求解开销（RTF 恢复 1.0）
- 不显式声明 `<inertial>`（省略时 sdformat 注入默认惯量）——接触检测只依赖碰撞几何与位姿，与惯量无关；曾用 500 kg 大质量"锚定"锥桶，实测无惯量时检测照常触发后删除（2026-08）

车辆侧：chassis 加 `body_collision` 包络盒（2.4×1.5×0.5 m，底面离地约 0.10 m；原 `chassis_collision` 是 0.05 m 小球，够不到锥桶），同 link 挂 `<sensor type="contact">`；world 加载 `contact-system`。

`ConeContactPlugin`（挂在车辆模型上）：

- 订阅话题按实体名**自动拼接** scoped 默认路径（应对约束 5），SDF 参数 `<contact_topic>` 仅作手动覆盖
- 从接触对实体名（`模型名::链接名::碰撞体名`）取模型名，按 `cone_` 前缀筛选，`std::set` 去重，首次接触发布一次
- transport 回调只置标志/写受锁容器，**ECM 写操作统一在 PreUpdate（仿真主线程）执行**

## 重置语义：为什么监听 INITIALIZED

"车辆重置 = 计数清零 + 锥桶复位到初始位姿（含残余速度清零，防漂移累积）"。触发信号选择 `/sim/racecar_event` 的 **INITIALIZED**，而非：

- **`/core/set_pose`**：它是通用位姿指令——`PlanningSimulatorNode` 回放模式下被**高频连续发布**用于驱动车辆运动，不具备重置语义，用它会导致计数被反复清零。
- **RESET 事件**：项目采用事件/状态双通道——事件（各层 → `/core/racecar_event` → `RacecarStateNode` 状态机）与状态（状态机 → `/core/racecar_state` → 仿真侧）。RESET 由 rqt/res_go 发布在 ROS 侧事件通道，被状态机消费，**从不出现在仿真侧的 `/sim/racecar_event` 上**（该话题只有 LOADED 与 INITIALIZED）。且时序上 RESET 是"重置开始"（车还在赛道中），INITIALIZED 是"重置完成"（车已回起点）——在前者时刻复位锥桶可能与仍在赛道上的车产生幽灵碰撞事件。

每次 RESET 必然以一次 INITIALIZED 收尾，因此监听 INITIALIZED 覆盖所有重置路径且时序安全。

## 后果与注意事项

- **车穿过锥桶、锥桶不动是预期行为**（约束 1 + 500 kg 质量），不要当 bug 修。
- **不要把锥桶改回 static 或轻质**：前者令检测失效（约束 2），后者拖垮 RTF（约束 4）。
- 锥桶被撞会有位移（删除 500 kg 惯量后比早期方案更明显），且无摩擦可依赖——重置时的位姿恢复与速度清零是防止跨轮次累积的兜底，不是可选项。
- 感知真值（`sense_cone_bbox` 按赛道 YAML 发布）与物理锥桶位置在被撞后存在毫米级偏差，当前接受。
- 若未来车辆切换为真物理驱动（`static: false` + `GazeboPhysicsDynamicsModel`），约束 1/2 失效，本方案的锥桶参数（质量/重力）应重新评估，可实现真实的撞飞效果。

## 验证记录（headless 实测，2026-07-26）

| 项目 | 结果 |
|---|---|
| RTF（196 锥桶 + 车） | 0.095 → **1.0** |
| 碰撞事件 | 每锥桶精确一条 |
| INITIALIZED 重置 | 锥桶精确回到初始位姿，计数清零后可重新触发 |
| 被撞位移 | < 6 mm |

复现方法见[碰撞调试指南](../guides/collision-debug.md)。
