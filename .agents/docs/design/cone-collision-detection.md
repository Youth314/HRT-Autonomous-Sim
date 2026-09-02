# 设计决策：车-锥桶碰撞检测

- 状态：已实施（2026-07）
- 相关代码：`has_gazebo/ConeContactPlugin`、`has_description/models/cones/*`、`racecar.sdf.xacro` 的 `chassis_collision`（包络盒）与 `cone_contact_sensor`、`base.sdf.xacro` 的 contact-system、`ros_gz_bridge.yaml` 的 `/sim/cone_collision`

## 背景与需求

需要检测车辆与锥桶的碰撞，每个锥桶仅统计一次，以 Gazebo 话题发布并桥接为 ROS 2 话题（`/sim/cone_collision`，`std_msgs/String`，内容为锥桶模型名）。要求使用 Gazebo 原生 contact sensor。

## 约束推导链（为什么方案长成现在这样）

以下每一条都经过实测确认，是理解当前实现的关键：

1. **车辆是"幽灵车"**：`racecar.yaml` 的 `racecar.static: false`，且 5 个 link 全部 `<gravity>false</gravity>`（`<kinematic>true</kinematic>` 已删除——Fortress 整条链路对其无实现，见下文"补充实证"）。动力学由 `RacecarCorePlugin` 装配的整车模型（如 `PacejkaFourWheelModel`）自积分，每步以模型级 `WorldPoseCmd` 直接写回位姿。物理引擎不参与车辆刚体积分——"车穿过锥桶"是该架构的固有行为，不是 bug。
2. **static 锥桶与幽灵车重叠时 contact sensor 会被触发**。引擎实际长期为 DART：gz-sim6 的 `<physics type>` 引擎名映射仅有 `dart`，早期把 `type="bullet"`（commit `0b42106`）当作引擎切换，实际静默回退 dartsim（日志恒定 `Loaded ignition::physics::dartsim::Plugin`），"static-static 接触在 bullet 下可算"的结论是 DART 时代误标。2026-08 用插件级 `<engine>` 真正加载 bullet 后接触检测彻底失效（见下文"引擎选择"）。锥桶为 `<static>true</static>`。
3. **Fortress 不支持 `collide_without_contact`**（该特性仅存在于 Gazebo classic，未移植到 gz-physics/DART），无法实现"只检测、无力反馈"的幽灵碰撞体。
4. **常规动态锥桶代价不可接受**：196 个带重力的动态锥桶持续压在地面上，DART 每步需求解 196 个持久接触，实测 RTF（real_time_factor，实时率）跌至 **0.095**，整个仿真慢约 10 倍。
5. ~~**Fortress 忽略 `<sensor><topic>` 覆盖**~~：**已证伪（2026-08 沙盒实测）**——自定义 `<topic>` 正常生效，消息落在自定义话题上。早期结论不成立。contact sensor 实际发布在 scoped 默认路径（`/world/<world>/model/<model>/link/chassis/sensor/cone_contact_sensor/contact`），但显式设置 `<topic>` 可覆盖。当前实现不写 `<topic>` 沿用默认路径，非受限于引擎。

## 备选方案

- **几何相交检测**（早期 `WorldCorePlugin` 思路，`base.sdf.xacro` 中有注释遗迹）：插件每步用包围球/OBB 判定相交，零物理开销。因需求明确要求原生 contact sensor 而放弃，其配套的运行时可视化工具类 `Visual.hpp` 已随之删除（可从 git 历史找回）。
- **轻质可撞飞锥桶**（真实 FSD 行为）：受约束 1（static 车推不动也挡不住）与约束 4（RTF）双重否决。

## 最终方案

锥桶为 **static 检测体**（4 个 `model.sdf` 统一处理）：

- `<static>true</static>` —— DART 为幽灵车与 static 锥桶计算接触，contact sensor 可检测；static 锥桶天然静止、零位移
- static 模型不做动力学积分，与地面零接触，天然消除约束 4 的求解开销（RTF 保持 1.0）
- 不显式声明 `<inertial>`——static 模型不做动力学积分，惯量完全无关；曾用 500 kg 大质量"锚定"锥桶，实测无惯量时检测照常触发后删除（2026-08）

车辆侧：chassis 的 `chassis_collision` 即包络盒（2.8×1.5×0.5 m，位姿 `0.35 0 0.1`，底面离地约 0.10 m；原 0.05 m 小球已并入移除，chassis 仅此一个碰撞体），同 link 挂 `<sensor type="contact">`；world 加载 `contact-system`。

`ConeContactPlugin`（挂在车辆模型上）：

- 订阅话题按实体名**自动拼接** scoped 默认路径（当前 sensor 不写 `<topic>` 的默认行为），SDF 参数 `<contact_topic>` 可手动覆盖（Fortress 下覆盖实测生效，见约束 5 证伪）
- 从接触对实体名（`模型名::链接名::碰撞体名`）取模型名，按 `cone_` 前缀筛选，`std::set` 去重，首次接触发布一次
- transport 回调只置标志/写受锁容器，**ECM 写操作统一在 PreUpdate（仿真主线程）执行**

## 重置语义：为什么监听 INITIALIZED

"车辆重置 = 计数清零（static 锥桶天然静止，无需位姿/速度恢复；`ResetCones` 保留的位姿写回对 static 实体被物理引擎忽略，无害）"。触发信号选择 `/sim/racecar_event` 的 **INITIALIZED**，而非：

- **`/core/set_pose`**：它是通用位姿指令——`PlanningSimulatorNode` 回放模式下被**高频连续发布**用于驱动车辆运动，不具备重置语义，用它会导致计数被反复清零。
- **RESET 事件**：项目采用事件/状态双通道——事件（各层 → `/core/racecar_event` → `RacecarStateNode` 状态机）与状态（状态机 → `/core/racecar_state` → 仿真侧）。RESET 由 rqt/res_go 发布在 ROS 侧事件通道，被状态机消费，**从不出现在仿真侧的 `/sim/racecar_event` 上**（该话题只有 LOADED 与 INITIALIZED）。且时序上 RESET 是"重置开始"（车还在赛道中），INITIALIZED 是"重置完成"（车已回起点）——在前者时刻复位锥桶可能与仍在赛道上的车产生幽灵碰撞事件。

每次 RESET 必然以一次 INITIALIZED 收尾，因此监听 INITIALIZED 覆盖所有重置路径且时序安全。

## 后果与注意事项

- **车穿过锥桶、锥桶不动是预期行为**（约束 1；static 锥桶天然静止），不要当 bug 修。
- **锥桶保持 static**：static 同时满足"可被检测"与"天然静止"；勿改回动态+轻质（会重新引入约束 4 的 RTF 问题）。
- static 锥桶被撞零位移、无摩擦顾虑——不再存在跨轮次漂移累积，重置只需清零计数。
- static 锥桶永不移动，感知真值（`sense_cone_bbox`）与物理锥桶位置完全一致（早期动态锥桶的毫米级偏差已消失）。
- 若未来车辆切换为真物理驱动（`static: false` + `GazeboPhysicsDynamicsModel`），约束 1 失效，锥桶参数（static/碰撞几何）应重新评估，可实现真实的撞飞效果。

## 引擎选择：为什么不用 bullet（2026-08 实测）

2026-08 曾用插件级 `<engine>` 强制加载 bullet（gz-physics5），实测三种致命缺陷后回退 dartsim：

1. **位姿写回被静默丢弃**：gz-sim6 对模型级 `WorldPoseCmd` 走 FreeGroup 路径（`Physics.cc`：`FindFreeGroup` → `freeGroup->RootLink()`），而 bullet 的 `FreeGroupFeatures::GetFreeGroupRootLink` 未实现（恒返回 invalid，注释 `Todo implement canonical links`，上游 ign-physics5 至今未实现）→ `WorldPoseCmd` 每步被静默跳过，幽灵车完全无法被 `RacecarCorePlugin` 移动。
2. **contact 特征缺失**：日志实证 `physics engine doesn't support contact features`（同时缺失 `CollisionFilterMask`）→ `cone_contact_sensor` / `ConeContactPlugin` 锥桶检测彻底失效。
3. **`<gravity>` 被忽略**：bullet `ConstructSdfLink` 只读 name/pose/inertial（`<kinematic>` 本栈本来就无实现、dart 下同样是 no-op，见"补充实证"），车辆 link 全部成为受重力动态刚体；`chassis_collision` 盒作为真实刚体落到地面、地面摩擦把车钉住（"几乎无法移动"）；改 `body_collision_pose` 只改变整车落定高度（显示模型移动），碰撞盒始终贴地（"原地不动"）。

结论：bullet 与"幽灵车 + contact sensor"架构根本性不兼容，仅靠配置无法修复，当前继续使用 dartsim。若未来切换真物理驱动（`static: false` + 恢复轮子碰撞/惯性），可重新评估 bullet。详见 `base.sdf.xacro` 的注释。

## 补充实证（2026-08，研究沙盒 headless 实测）

在 `research/gazebo-engine/`（git 忽略的调研沙盒）对 Fortress 6.17.1 + ign-physics5 做了隔离验证，结论如下：

- **`<kinematic>` 在本栈是 no-op，已从 racecar.sdf.xacro 删除**。源码层确认：sdformat12（12.9.0）`sdf::Link` 只有 `EnableGravity()` 无 `Kinematic()` 访问器；gz-sim6 无 `Kinematic` 组件；ign-physics5 dartsim `SDFFeatures.cc` 的 `ConstructSdfLink` 只读 name/inertial/`EnableGravity()`/pose/collision。SDF 元素被"解析即丢弃"。
- **dart 下 `<gravity>false` 可靠生效**（映射 `BodyNode::mGravityMode`）；bullet 下被忽略。
- **幽灵车的物理语义**（力驱动对照实验，单 server 干净环境）：dart 下 kinematic 盒与普通动态盒行为完全一致——响应外力（a=F/m，惯性被尊重）、碰撞参与动量交换（等同质量完全非弹性碰撞 v 折半）、撞 static 盒被完全挡停（v→0）。**"车穿过锥桶"唯一根因是 `WorldPoseCmd` 每步写回覆盖位置**，而非 kinematic 豁免碰撞；若只靠物理推进，幽灵车会被锥桶挡停。
- **约束 5 证伪**：自定义 `<sensor><topic>` 生效（见上）。

## 验证记录（headless 实测，2026-07-26）

| 项目 | 结果 |
|---|---|
| RTF（196 锥桶 + 车） | 0.095 → **1.0** |
| 碰撞事件 | 每锥桶精确一条 |
| INITIALIZED 重置 | 锥桶精确回到初始位姿，计数清零后可重新触发 |
| 被撞位移 | < 6 mm |

> 注：上表为 2026-07-26 的动态锥桶记录。2026-08 锥桶改 `static` 后（引擎仍为 DART），碰撞事件仍每锥桶精确一条，锥桶零位移、RTF 不受影响。

复现方法见[碰撞调试指南](../guides/collision-debug.md)。
