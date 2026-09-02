# Sense Cone BBox Pub 架构说明（当前版本）

## 1. 目标与范围

当前 `sense_cone_bbox_pub_node` 架构目标：

1. 维护并发布 `/sense_cone_bbox`。
2. 地图来源基于现有 `has_description/tracks/<scope>/*.track.json`。
3. 地图处理逻辑按模块拆分，便于后续继续扩展噪声、漏检、误检、模式切换等功能。

当前版本聚焦于：

- 当前帧可见范围裁减（已实现）
- 噪声处理（接口预留，暂未实现）
- 操作汇总（`UpdateOp` 作为节点内部状态变更工具）

---

## 2. 模块划分

### 2.1 公共地图类型与加载层

- 文件：
  - `has_core/common/MapTypes.hpp`
  - `has_core/common/MapLoader.hpp`
- 主要功能：
  1. 从 `HAS_CONFIG_DIR/launch.yaml` 读取 `track.name`
  2. 自动加载 `has_description/tracks/<scope>/<track>.track.json`
  3. 将现有赛道 JSON 字段转换为 `std::vector<ConeRecord>`

说明：`SenseConeBBoxPubNode` 与 `LidarOutputPubNode` 复用同一套地图加载逻辑。

### 2.2 检测输出类型层

- 文件：`has_core/topics/sense_cone_bbox_pub/SenseConeBBoxTypes.hpp`
- 命名空间：`has::sense_cone_bbox_pub`
- 主要类型：
  - `DetectionRecord`
  - `UpdateType`
  - `UpdateOp`

说明：

1. `DetectionRecord` 基于 `common::ConeRecord`，仅额外补充检测结果特有的 `score`。
2. 这里的 `UpdateOp` 是 `/sense_cone_bbox` 节点内部状态变更工具，语义由本节点定义。

### 2.3 地图处理层

- 文件：
  - `has_core/topics/sense_cone_bbox_pub/SenseConeBBoxMapProcessor.h`
  - `has_core/topics/sense_cone_bbox_pub/SenseConeBBoxMapProcessor.cpp`
- 命名空间：`has::sense_cone_bbox_pub`
- 功能分段：
  1. `SetMapData(...)`：接收整图
  2. `SetConfig(...)`：接收配置
  3. `ProcessFrame(...)`：可见裁减 -> 噪声占位 -> 生成当前帧检测表操作
  4. `TakeGeneratedOps()`：回传本帧 `UpdateOp`
  5. `Reset()`：清空处理层上一帧可见状态

说明：`Processor` 不依赖 `yaml-cpp`，配置解析由主节点负责。

### 2.4 主节点编排层

- 文件：
  - `has_core/topics/sense_cone_bbox_pub/SenseConeBBoxPubNode.h`
  - `has_core/topics/sense_cone_bbox_pub/SenseConeBBoxPubNode.cpp`
- 类：`has::SenseConeBBoxPubNode`
- 职责：
  1. 订阅输入：`/sim/lidar/points`、`/sim/odom`、`/tf_static`
  2. 读取配置文件 `has_core/config/sense_cone_bbox_pub.yaml`
  3. 调用 `MapLoader` 加载整图，调用 `Processor` 进行每帧处理
  4. 应用 `UpdateOp` 到内部检测表并发布 `/sense_cone_bbox`

---

## 3. 数据流

### 3.1 启动阶段

1. 主节点初始化参数：`publish_rate`、`topic_name`。
2. 主节点调用 `MapLoader::LoadFromTrackConfig()` 装载整图。
3. 主节点将整图通过 `SetMapData(...)` 传入 `Processor`。
4. 主节点读取 `sense_cone_bbox_pub.yaml`，构造 `Processor::Config` 并调用 `SetConfig(...)`。

### 3.2 运行阶段（每个发布周期）

1. 从主节点缓存读取 `t_world_map`、`t_world_vehicle`、时间戳状态（快照）。
2. 锁外调用 `Processor::ProcessFrame(...)`。
3. 获取 `TakeGeneratedOps()`。
4. `Processor` 对当前可见目标生成 `Upsert`，对上一帧可见但当前不可见的目标生成 `Erase`。
5. 主节点将 `UpdateOp` 合并到 `pending_ops_`，应用到 `detection_table_`。
6. 若检测表有变化则重建 `cached_detection_msg_`，否则只刷新时间戳。
7. 发布 `/sense_cone_bbox`。

---

## 4. 主节点内部存储模型

主节点内部核心结构：

1. `detection_table_`：`id -> DetectionRecord`，用于 O(1) 增删改。
2. `publish_order_`：稳定输出顺序，避免哈希表无序导致帧间顺序抖动。
3. `pending_ops_`：待应用增量操作队列。
4. `cached_detection_msg_`：缓存消息，无改动时直接复用。

---

## 5. 坐标与历史约定

当前保持旧节点历史语义：

1. `Detection3DArray.header.frame_id` 仍填 `map`。
2. `Detection3D.bbox.center` 仍填 lidar 坐标系下的检测框中心与姿态。
3. `Detection3D.bbox.size` 固定取自 `sense_cone_bbox_pub.yaml` 中的 `bbox.size`。
4. `Detection3D.id` 仍按发布数组顺序从 0 递增。

---

## 6. 配置来源

### 6.1 运行配置（轨迹选择）

- 来源：`HAS_CONFIG_DIR/launch.yaml`
- 关键字段：`track.name`

### 6.2 地图处理配置

- 文件：`has_core/config/sense_cone_bbox_pub.yaml`；雷达挂载不在此定义，唯一真源为 `has_description/config/racecar.yaml` 的 `sensors.lidar`（见 .agents/docs/design/coordinate-system.md）
- 当前字段：
  - `lidar.range_min`
  - `lidar.range_max`
  - `lidar.fov_deg`
  - `bbox.size.{x,y,z}`
  - `delay.{mode,fixed_ms}`（时间戳策略见 `delay` 段注释：无延迟用节点时钟 now()=sim 时间，延迟启用用 odom sim 源戳）

---

## 7. 当前限制

1. 噪声处理接口已预留，但实际逻辑未实现。
2. 当前 `MapLoader` 中的 `id` 来源于 cone 数组顺序（从 1 开始），依赖赛道文件顺序稳定。
3. 当前检测表每帧表达的是“当前可见检测集合”，不是 `/lidar_output` 的增量建图集合。

---

## 8. 后续扩展建议

1. 在 `SenseConeBBoxMapProcessor::ApplyNoiseInPlace` 中实现漏检、误检、类别扰动、位置扰动。
2. 若需要调试每个阶段，可为 `UpdateOp` 增加“变更原因”或“来源阶段”字段。
3. 若未来要支持事件重置，可由主节点调用 `Processor::Reset()` 并清空检测表。
