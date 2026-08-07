# 时间戳系统现状盘点

- 状态：现状盘点（2026-08）；动态 TF 时间戳可切换（`timestamp_source` 参数）已实施，其余待决策
- 相关代码：hps_gazebo 的 `OdomPubPlugin`；hps_core 的 `CurrentPosePubNode` / `INSOutputPubNode` / `LidarOutputPubNode` / `SenseConeBBoxPubNode` / `FinalWaypointsPubNode` / `GlobalMapMarkerNode` / `RacecarMeshPubNode` / `TFPubNode` / `EcuMsgPubNode`；ros_gz_bridge

## 1. 时间基准定义

- **sim 时间**：Gazebo 仿真时间（`gz::sim::UpdateInfo.simTime`）。传感器数据链（odom、点云等）统一使用。
- **墙钟**：ROS 节点 `get_clock()->now()`（`RCL_SYSTEM_TIME`，即系统时间）。
- **stamp=0**：静态 TF / 未设置时间戳的消息。
- 全系统**未启用** `/use_sim_time`，也**无 `/clock` 桥接**——所有 `now()` 都是墙钟。

## 2. 全量话题时间戳来源

| 话题 | 生产者 | 时间戳来源 | 基准 | 代码位置 |
|---|---|---|---|---|
| `/sim/odom` | OdomPubPlugin（gz 插件） | `info.simTime` | **sim** | `OdomPubPlugin.cpp:51` |
| `/sim/lidar/points` | gz bridge | gz 消息头（传感器时间）直接拷入 | **sim** | `sensor_msgs.cpp` `convert_gz_to_ros(header)` |
| `/current_pose` | CurrentPosePubNode | 继承 odom `header.stamp` | **sim** | `CurrentPosePubNode.cpp:80` |
| `/INSOutput` | INSOutputPubNode | 继承 odom `header.stamp` | **sim** | `INSOutputPubNode.cpp:154` |
| `/lidar_output` | LidarOutputPubNode | 对齐 odom `latest_odom_stamp_`；**无 odom 时回退墙钟 `this->now()`** | **sim**（兜底墙钟） | `LidarOutputPubNode.cpp:82,344,364` |
| `/core/racecar_mesh` | RacecarMeshPubNode | 继承 odom stamp；**兜底定时器用墙钟 `this->now()`** | **sim**（兜底墙钟） | `RacecarMeshPubNode.cpp:153,192` |
| `/sense_cone_bbox` | SenseConeBBoxPubNode | **可配** `timestamp_source`：`system`=墙钟 `Clock(RCL_SYSTEM_TIME)`（默认）/ `lidar`=最新 lidar stamp | **混合**（默认墙钟） | `SenseConeBBoxPubNode.cpp:373,389-397` |
| `/final_waypoints` | FinalWaypointsPubNode | `get_clock()->now()` | **墙钟** | `FinalWaypointsPubNode.cpp:360` |
| `/core/global_map` marker | GlobalMapMarkerNode | `get_clock()->now()` | **墙钟** | `GlobalMapMarkerNode.cpp:95` |
| 动态 TF `map→base_link` | TFPubNode | `get_clock()->now()` | **墙钟** | `TFPubNode.cpp` `appendMapToBaseLinkFromOdom` |
| 静态 TF | TFPubNode | `rclcpp::Time(0)` | 0 | `TFPubNode.cpp` |
| `/ECU_msg` | EcuMsgPubNode | **未设置**（header.stamp 恒 0） | 0 | `EcuMsgPubNode.cpp` |
| `/core/set_pose` | planning_simulator | `geometry_msgs/Pose`，**无 header** | — | — |
| `/command` | planning_simulator | `autoware_msgs/Command`，**无 header**（speed/angle/dv_state） | — | — |
| `/core/racecar_state` | 状态机 → bridge | `std_msgs/String`，无 stamp | — | — |
| `/sim/racecar_event` `/sim/cone_collision` | gz transport | `StringMsg`，无 ROS stamp | — | — |

## 3. 时间源流向

```
sim 链（自洽）                   墙钟链                        无时间戳
────────────                    ──────                        ────────
info.simTime (gz)
   ├─ /sim/odom ──→ /current_pose        /final_waypoints        /core/set_pose
   ├─ /sim/lidar/points (bridge)         /core/global_map marker  /command
   ├─ /INSOutput                        /sense_cone_bbox(默认)   /ECU_msg(stamp=0)
   ├─ /lidar_output(对齐odom)
   ├─ /core/racecar_mesh
   └─ (TF 应为 sim，但实际)            动态 TF map→base_link    静态 TF(stamp=0)
```

## 4. 关键问题：动态 TF 用墙钟（foxglove 点云瞬移根因）

- 点云 `header.stamp` 是 **sim 时间**，动态 TF `map→base_link` 是**墙钟**，两个时钟不同源。
- foxglove 按点云时间戳在 TF 缓冲中查找变换，找不到精确匹配 → 落到历史/近似时刻的车位姿 → 表现"瞬移到某一刻车所在位置、非平滑跟随"。
- 这是当前全系统**唯一**对 foxglove 显示有实质影响的时钟错配。

### 已实施：`timestamp_source`（tf.yaml 配置）

`tf.yaml` 顶层新增 **`timestamp_source`**（默认 `sim`），由 `TFPubNode::loadTFConfig` 经 `ManagedNode::LoadPackageYaml` 读取（tf.yaml 重构为 `{timestamp_source, transforms: [...]}` 结构）：

- `sim`：动态 TF 用 odom 消息的 sim 时间戳（与点云/odom 同源，foxglove 精确匹配，推荐）
- `system`：用墙钟 `get_clock()->now()`（旧行为）

切换方式：改 `hps_core/config/tf.yaml` 后重启节点（symlink-install 无需 rebuild）。不单独启动节点，故不提供 ROS 参数覆盖。静态 TF（stamp=0）不受影响。

## 5. 先例：SenseConeBBoxPubNode 的 `timestamp_source`

`sense_cone_bbox_pub.yaml` 的 `publish.timestamp_source` 支持 `system`（墙钟，默认）与 `lidar`（订阅 `/sim/lidar/points` 缓存 `latest_lidar_stamp_` 用于输出）。这是系统内"订阅参考话题、对齐其时间戳"的既有模式，可作为后续时间戳统一的参考实现。

## 6. 边界情况

- **暂停时**：sim 时间不推进 → odom/点云 stamp 重复 → `current_pose` 出现 "Non-increasing timestamp" 告警（已有日志），属预期行为。
- **兜底分支**：`/lidar_output` 与 `/core/racecar_mesh` 在参考话题未就绪时回退墙钟，导致短暂混用。
- **`/ECU_msg`**：header.stamp 未设置（恒 0），下游若依赖时间戳需注意。

## 7. 现状结论

- 传感器/真值链（odom、点云、current_pose、INS、lidar_output、racecar_mesh）已统一 **sim 时间**，自洽。
- 动态 TF 用墙钟是**唯一结构性错配**，也是 foxglove 点云显示问题的根因。
- 其余墙钟话题（final_waypoints、global_map marker、sense_cone_bbox 默认）属路径/可视化辅助，不与传感器链混用，暂不影响一致性。

## 8. 统一输出延迟机制（2026-08）

为传感器/算法话题模拟**链路时延**，与 gz 侧命令延迟线（`command_delay`）配套、语义一致。

### 8.1 语义

- **延迟 δ = 送达时参考 sim 时间 − 消息 `header.stamp`**（数据年龄 at arrival）。
- 铁律：**只延送达、不改写时间戳**——`header.stamp` 保持源 sim 戳，年龄才可测（与 INS 卡顿"冻结内容、刷新戳"相反）。
- 参考时钟：**sim 时间**，键控在数据自带戳（`/sim/odom`）；不依赖墙钟，实时率 0.5x/2x、暂停均不影响语义。

### 8.2 实现

- `hps_core/common/DelayedPublisher.hpp`：纯缓冲工具（按 `release_stamp` 放行、零阶保持、不阻塞，规避单线程 executor 饿死订阅回调）。节点算好一帧后 `Push(msg, source_stamp+δ)`，每 tick `GetDue(ref_stamp)` 取应发帧；`δ=0` 时透明直通。
- `hps_core/common/DelayConfig.hpp`：`delay:{mode, fixed_ms}` 纯解析（不涉及文件 IO，文件加载走各节点 `LoadPackageYaml`）。

### 8.3 覆盖话题与参考戳

| 话题 | 参考/source 戳 | 特别说明 |
|---|---|---|
| `/current_pose` | odom `header.stamp` | — |
| `/INSOutput` | odom `header.stamp` | 正常路径与 stutter 冻结路径统一走延迟 |
| `/lidar_output` | `latest_odom_stamp_` | RESET 时清空延迟缓冲，丢弃重置前滞留消息 |
| `/sense_cone_bbox` | odom 戳 | **delay>0 时输出戳强制 odom sim 戳**（覆盖 `timestamp_source=system` 墙钟） |
| `/final_waypoints` | odom 戳 | **delay>0 时 `header.stamp` 从墙钟改 odom sim 戳** |

### 8.4 边界

- **量化**：输出按发布周期（1/rate）取齐，δ 小于一个 tick 时实际生效延迟在 0~1 tick 间抖动。
- **启动期**：头 ~δ 秒无发布（缓冲填充）属预期，非故障。
- **暂停时**：sim 时间不推进 → 延迟缓冲停止放行，恢复后继续，语义正确。
