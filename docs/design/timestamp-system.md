# 时间戳系统现状盘点

- 状态：现状盘点（2026-08）；全数据链已启用 `use_sim_time`（`/clock` 桥 + yaml 开关 + create_timer），动态 TF 固定 sim 戳，`timestamp_source` 配置已移除
- 相关代码：has_gazebo 的 `OdomPubPlugin`；has_core 的 `CurrentPosePubNode` / `INSOutputPubNode` / `LidarOutputPubNode` / `SenseConeBBoxPubNode` / `FinalWaypointsPubNode` / `RacecarMeshPubNode` / `ConeMeshPubNode` / `GroundTruthPubNode` / `TFPubNode` / `EcuMsgPubNode`；ros_gz_bridge；`base.sdf.xacro` SceneBroadcaster

## 1. 时间基准定义

- **sim 时间**：Gazebo 仿真时间（`gz::sim::UpdateInfo.simTime`）。传感器数据链（odom、点云等）统一使用。
- **墙钟**：未启用 use_sim_time 的节点 `now()`（`RCL_SYSTEM_TIME`，即系统时间）。
- **stamp=0**：静态 TF / 未设置时间戳的消息。
- 全链路时钟统一：已桥接 `/world/default_world/clock`（gz.msgs.Clock）→ ROS `/clock`，数据链节点启用 `use_sim_time`
  （`HAS_CONFIG_DIR/launch.yaml` 顶层键 `use_sim_time`，rqt GUI「跟随仿真时间」可配置），其 `now()` / `create_timer`
  即 sim 时间，暂停时同步冻结。未启用 use_sim_time 的节点（rqt 控制面板、has_testing、foxglove_bridge、
  parameter_bridge）仍为墙钟。

## 2. 全量话题时间戳来源

| 话题 | 生产者 | 时间戳来源 | 基准 | 代码位置 |
|---|---|---|---|---|
| `/sim/odom` | OdomPubPlugin（gz 插件） | `info.simTime` | **sim** | `OdomPubPlugin.cpp:51` |
| `/sim/lidar/points` | gz bridge | gz 消息头（传感器时间）直接拷入 | **sim** | `sensor_msgs.cpp` `convert_gz_to_ros(header)` |
| `/current_pose` | CurrentPosePubNode | 继承 odom `header.stamp` | **sim** | `CurrentPosePubNode.cpp:80` |
| `/INSOutput` | INSOutputPubNode | 继承 odom `header.stamp` | **sim** | `INSOutputPubNode.cpp:154` |
| `/lidar_output` | LidarOutputPubNode | 对齐 odom `latest_odom_stamp_` | **sim** | `LidarOutputPubNode.cpp:82,344,364` |
| `/core/racecar_mesh` | RacecarMeshPubNode | 继承 odom stamp，100Hz 定时器节流重发 | **sim** | `RacecarMeshPubNode.cpp` `OnPublishTimer` |
| `/core/cone_mesh` | ConeMeshPubNode | `this->now()`，1Hz 兜底重发 | **sim** | `ConeMeshPubNode.cpp` `PublishConeEntity` |
| `/core/ground_truth` | GroundTruthPubNode | `this->now()`，1Hz 兜底重发 | **sim** | `GroundTruthPubNode.cpp` `PublishConeMap` |
| `/sense_cone_bbox` | SenseConeBBoxPubNode | 无延迟用 `this->now()`；delay 启用用 odom sim 戳 | **sim** | `SenseConeBBoxPubNode.cpp` `OnPublishTimer` |
| `/final_waypoints` | FinalWaypointsPubNode | `this->now()`（use_sim_time 下即 sim） | **sim** | `FinalWaypointsPubNode.cpp:370` |
| 动态 TF `map→base_link` | TFPubNode | 固定 odom `header.stamp` | **sim** | `TFPubNode.cpp` `appendMapToBaseLinkFromOdom` |
| 静态 TF | TFPubNode | `rclcpp::Time(0)` | 0 | `TFPubNode.cpp` |
| `/ECU_msg` | EcuMsgPubNode | **未设置**（header.stamp 恒 0） | 0 | `EcuMsgPubNode.cpp` |
| `/core/set_pose` | planning_simulator | `geometry_msgs/Pose`，**无 header** | — | — |
| `/command` | planning_simulator / rqt | `autoware_msgs/Command`，**无 header**（speed/angle/dv_state） | — | — |
| `/core/racecar_state` | 状态机 → bridge | `std_msgs/String`，无 stamp | — | — |
| `/sim/racecar_event` `/sim/cone_collision` | gz transport | `StringMsg`，无 ROS stamp | — | — |

## 3. 时间源流向

```
sim 链（自洽，数据链节点 use_sim_time）         无时间戳
─────────────────────────────────              ────────
info.simTime (gz)                              /core/set_pose
   ├─ /world/default_world/clock ──→ /clock    /command
   ├─ /sim/odom ──→ /current_pose              /ECU_msg(stamp=0)
   ├─ /sim/lidar/points (bridge)               静态 TF(stamp=0)
   ├─ /INSOutput
   ├─ /lidar_output(对齐odom)
   ├─ /sense_cone_bbox
   ├─ /final_waypoints
   ├─ /core/racecar_mesh
   ├─ /core/cone_mesh
   ├─ /core/ground_truth
   └─ 动态 TF map→base_link（odom 戳）

墙钟链（rqt 控制面板、has_testing、foxglove_bridge、parameter_bridge）
── 不参与 sim 时钟，交互/工具节点
```

## 4. 关键问题已解决：动态 TF 固定用 sim 时间戳

- 历史问题：点云 `header.stamp` 是 **sim 时间**，动态 TF `map→base_link` 曾用**墙钟**，两钟不同源 → foxglove 按点云戳查 TF 找不到精确匹配 → "瞬移"。
- 现状：`TFPubNode` 动态 TF **固定用 odom 的 sim 时间戳**（`tf.yaml` 不再有 `timestamp_source` 配置），与点云/odom 同源，foxglove 精确匹配。静态 TF（stamp=0）不受影响。

## 5. 时钟统一先例（已移除的 timestamp_source）

早期方案：`tf.yaml` / `sense_cone_bbox_pub.yaml` 提供 `timestamp_source` 在"墙钟 / sim"间切换。启用 use_sim_time 后 `now()` 统一为 sim，该配置已删除；`SenseConeBBoxPubNode` 不再订阅 `/sim/lidar/points` 对齐戳（无延迟用 `now()`，delay 启用用 odom 戳）。

## 6. 边界情况

- **暂停/继续**：use_sim_time 节点定时器与 `now()` 随 `/clock` 冻结 → 数据链整体停摆（含延迟缓冲停发），恢复后同步继续。gz 侧 `info.paused` 短路 + 命令延迟线（sim 时间键控）天然一致。不再出现暂停时墙钟定时器重发同戳消息的 "Non-increasing timestamp" 告警。
- **延迟缓冲暂停后追赶**：长暂停后恢复，`release_stamp` 已过期的中间帧被丢弃、直接跳到最新到期帧（数据年龄语义：过旧数据作废，属预期）。
- **`use_sim_time: false`（调试/遗留）**：延迟机制依赖 sim 参考钟，关闭时 `now()` 回墙钟、延迟年龄计算失真——仅用于诊断，勿依赖延迟语义。
- **rqt 墙钟命令链**：rqt 控制面板保持墙钟，暂停时仍发 `/command`；插件端 `OnCmdMsg` 单值覆盖（无队列积压），恢复后取最新命令（暂停中改命令 → 延迟线跳变，属测试预置特性）。
- **启动期**：首个 `/clock` 到达前 `now()==0`，定时器不触发（数据链等 odom/时钟自然静默）；`racecar_mesh` 100Hz 与 `cone_mesh` 1Hz 定时器均有 `now()>0` 守卫。
- **`/ECU_msg`**：header.stamp 未设置（恒 0），下游若依赖时间戳需注意。

## 7. 现状结论

- 全数据链（odom、点云、current_pose、INS、lidar_output、sense_cone_bbox、final_waypoints、racecar_mesh、cone_mesh、ground_truth、动态 TF）已统一 **sim 时间**，且定时器/时钟/延迟全部同源。
- 暂停/继续语义由 `/clock` 冻结/推进自然承载，无需任何节点感知暂停。
- 残留墙钟节点均为交互/工具性质，不与传感器链混用。

## 8. 统一输出延迟机制（2026-08）

为传感器/算法话题模拟**链路时延**，与 gz 侧命令延迟线（`command_delay`）配套、语义一致。

### 8.1 语义

- **延迟 δ = 送达时参考 sim 时间 − 消息 `header.stamp`**（数据年龄 at arrival）。
- 铁律：**只延送达、不改写时间戳**——`header.stamp` 保持源 sim 戳，年龄才可测（与 INS 卡顿"冻结内容、刷新戳"相反）。
- 参考时钟：**sim 时间**。`release_stamp` 键控在数据源戳（`/sim/odom`），放行参考钟 `GetDue` 传节点时钟 `this->now()`（use_sim_time 下即 sim 时间）。实时率 0.5x/2x、暂停均不影响语义。

### 8.2 实现

- `has_core/common/DelayedPublisher.hpp`：纯缓冲工具（按 `release_stamp` 放行、零阶保持、不阻塞，规避单线程 executor 饿死订阅回调）。节点算好一帧后 `Push(msg, source_stamp+δ)`，每 tick `GetDue(this->now())` 取应发帧；`δ=0` 时透明直通。暂停时 `now()` 冻结 + 定时器不触发 → 缓冲自然停发。
- `has_core/common/DelayConfig.hpp`：`delay:{mode, fixed_ms}` 纯解析（不涉及文件 IO，文件加载走各节点 `LoadPackageYaml`）。

### 8.3 覆盖话题与参考戳

| 话题 | 参考/source 戳 | 特别说明 |
|---|---|---|
| `/current_pose` | odom `header.stamp` | — |
| `/INSOutput` | odom `header.stamp` | 正常路径与 stutter 冻结路径统一走延迟 |
| `/lidar_output` | `latest_odom_stamp_` | RESET 时清空延迟缓冲，丢弃重置前滞留消息 |
| `/sense_cone_bbox` | odom 戳（delay 启用） | **delay>0 时输出戳强制 odom sim 戳**；无延迟用 `now()` |
| `/final_waypoints` | odom 戳 | **delay>0 时 `header.stamp` 用 odom sim 戳** |

### 8.4 边界

- **量化**：输出按发布周期（1/rate）取齐，δ 小于一个 tick 时实际生效延迟在 0~1 tick 间抖动。参考钟 `now()` 粒度 = `/clock` 频率（`base.sdf.xacro` 的 SceneBroadcaster `time_publishing_frequency=1000` → 1ms）。
- **启动期**：头 ~δ 秒无发布（缓冲填充）属预期，非故障。
- **暂停时**：`/clock` 不推进 → 定时器/延迟缓冲停止放行，恢复后继续，语义正确；长暂停后恢复丢弃过期中间帧（见 §6）。
