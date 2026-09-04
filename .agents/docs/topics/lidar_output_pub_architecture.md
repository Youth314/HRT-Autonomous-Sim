# Lidar Output Pub 架构说明（当前版本）

## 1. 目标与范围

当前 `lidar_output_pub_node` 架构目标：

1. 维护并发布 `/lidar_output`（仅填 `header` 与 `global_bounding_box_array`）。
2. 地图来源基于现有 `has_description/tracks/<scope>/*.track.json`。
3. 地图处理逻辑按模块拆分，便于后续继续扩展噪声、杂桶、模式切换等功能。

当前版本聚焦于：

- 基于可见范围的增量建图（已实现：真实桶首次可见入图，离开视野不删除；杂桶可按 TTL 删除）
- 杂桶噪声（已实现：`none` / `visible_offset`，仅在真桶可见时处理生成与删除）
- 颜色模式分发（已实现：`accurate` / `no_color` / `partial_noise`）
- 位置噪声（已实现：`none` / `normal`，按 cone 固定采样并在所有其他噪声后叠加）
- 操作汇总（`UpdateOp` 生成并回传主节点）

---

## 2. 模块划分

### 2.1 公共类型层（唯一信源）

- 文件：`has_core/common/MapTypes.hpp`
- 命名空间：`has::common`
- 主要类型：
  - `ConeRecord`
  - `UpdateType`
  - `UpdateOp`

说明：所有模块都应只依赖该文件中的结构，避免重复定义。

### 2.2 地图加载层

- 文件：`has_core/common/MapLoader.hpp`
- 类：`has::common::MapLoader`
- 功能：
  1. 从 `HAS_CONFIG_DIR/launch.yaml` 读取 `track.name`
  2. 自动加载 `has_description/tracks/<scope>/<track>.track.json`
  3. 将现有赛道 JSON 字段转换为 `std::vector<ConeRecord>`

说明：当前已适配现有 `tracks` 格式（`name/color/size/x/y/z/roll/pitch/yaw`）。

### 2.3 地图处理层

- 文件：
  - `has_core/topics/lidar_output_pub/LidarOutputMapProcessor.h`
  - `has_core/topics/lidar_output_pub/LidarOutputMapProcessor.cpp`
- 命名空间：`has::lidar_output_pub`
- 功能分段：
  1. `SetMapData(...)`：接收整图
  2. `SetConfig(...)`：接收配置
  3. `ProcessFrame(...)`：可见裁减 -> 杂桶噪声 -> 颜色模式处理 -> 位置噪声 -> 增量建图/标签更新 -> 生成总操作
   当前实现中，若启用 `clutter_noise.visible_offset`，会先围绕当前可见真桶生成或维护活跃杂桶，再进入颜色与位置噪声处理。
  4. `TakeGeneratedOps()`：回传本帧 `UpdateOp`
  5. `ResetIncrementalMap()`：清空已入图目标，供车辆重置时重新建图

说明：`Processor` 不依赖 `yaml-cpp`，配置解析由主节点负责。

### 2.4 主节点编排层

- 文件：
  - `has_core/topics/lidar_output_pub/LidarOutputPubNode.h`
  - `has_core/topics/lidar_output_pub/LidarOutputPubNode.cpp`
- 类：`has::LidarOutputPubNode`
- 职责：
  1. 订阅位姿与重置输入：`/sim/odom`、`/tf_static`、`/core/racecar_event`
  2. 读取配置文件 `has_core/config/lidar_output_pub.yaml`
  3. 调用 `MapLoader` 加载整图，调用 `Processor` 进行每帧处理
  4. 应用 `UpdateOp` 到内部存储并发布 `/lidar_output`

---

## 3. 数据流

### 3.1 启动阶段

1. 主节点初始化参数：`publish_rate`、`topic_name`。
2. 主节点调用 `MapLoader::LoadFromTrackConfig()` 装载整图。
3. 主节点将整图通过 `SetMapData(...)` 传入 `Processor`。
4. 主节点读取 `lidar_output_pub.yaml`，构造 `Processor::Config` 并调用 `SetConfig(...)`。

### 3.2 运行阶段（每个发布周期）

1. 从主节点缓存读取 `t_world_map`、`t_world_vehicle`（快照）。
2. 锁外调用 `Processor::ProcessFrame(...)`。
3. 获取 `TakeGeneratedOps()`。
4. `Processor` 对首次可见目标生成 `Upsert`；若杂桶生命周期导致 `Erase`，或颜色噪声 TTL 过期后在再次可见时发生重判，也会输出新的增量操作。
5. 主节点将 `UpdateOp` 合并到 `pending_ops_`，应用到 `cone_table_`。
6. 若图有变化则重建 `cached_output_msg_`，否则只刷新时间戳。
7. 发布 `/lidar_output`。

### 3.3 重置阶段

1. 主节点收到 `/core/racecar_event` 中的 `RESET`。
2. 主节点调用 `Processor::ResetIncrementalMap()` 清空处理层已入图状态。
3. 主节点清空 `cone_table_`、`publish_order_`、`pending_ops_` 与发布缓存。
4. 后续收到新的位姿后，从空图重新按首次可见策略增量建图。

---

## 4. 主节点内部存储模型

主节点内部核心结构：

1. `cone_table_`：`id -> ConeRecord`，用于 O(1) 增删改。
2. `publish_order_`：稳定输出顺序，避免哈希表无序导致帧间顺序抖动。
3. `pending_ops_`：待应用增量操作队列。
4. `cached_output_msg_`：缓存消息，无改动时直接复用。

---

## 5. 线程安全与性能策略

当前策略：

1. 共享状态（odom/tf/map存储）受 `state_mutex_` 保护。
2. 计算密集步骤（`ProcessFrame`）在锁外执行，减少锁占用。
3. 锁内仅做：
  - 状态快照
  - `UpdateOp` 合并
  - 内存图更新
  - 发布缓存更新

---

## 6. 配置来源

### 6.1 运行配置（轨迹选择）

- 来源：`HAS_CONFIG_DIR/launch.yaml`
- 关键字段：`track.name`

### 6.2 地图处理配置

- 文件：`has_core/config/lidar_output_pub.yaml`；雷达挂载不在此定义，唯一真源为 `has_description/config/racecar.yaml` 的 `sensors.lidar`（见 .agents/docs/design/coordinate-system.md）
- 当前字段：
  - `lidar.range_min`
  - `lidar.range_max`
  - `lidar.fov_deg`（`[min_deg, max_deg]` 方位角区间，相对雷达 +x 轴、0° 为车头、+y 侧为正，支持非对称）
  - `lidar.crop_mode`（`sector`=扇形 range+fov；`rectangle`=矩形走廊 rect 参数，矩形模式下忽略距离环与方位角区间）
  - `lidar.rect.{length,width}`（矩形走廊：从雷达沿 +x 向前延伸、沿车中轴 ±y 对称）
  - `clutter_noise.mode`
  - `clutter_noise.visible_offset.{spawn_prob_per_visible_cone,ttl_frames_base,ttl_frames_random,delete_prob_after_ttl,offset_distance_min,offset_distance_max}`
  - `color.mode`
  - `color.partial_noise.{lock_correct_distance,min_wrong_prob,max_wrong_prob,ttl_frames_base,ttl_frames_random}`
  - `position_noise.mode`
  - `position_noise.normal.stddev.{x,y,z}`

---

## 7. 当前限制

1. `clutter_noise.visible_offset` 当前按“每个当前可见真桶最多维护一个活跃杂桶”实现；杂桶围绕真桶随机偏移生成，达到 TTL 后仅在真桶再次可见时按删除概率决定是否删除。
2. 仅输出 `global_bounding_box_array`，`local` 与 `pose` 保持默认。
3. 当前 `MapLoader` 中的 `id` 来源于 cone 数组顺序（从 1 开始），依赖赛道文件顺序稳定。
4. 真实桶采用“首次看到即入图”策略，重复观测不做融合或位置更新；杂桶则可由噪声逻辑额外生成和删除。
5. `partial_noise` 当前按“距离越远越容易出错，进入近距离后恢复正确并锁定”实现；错误颜色中 50% 为 `100`，50% 为其他颜色之一；每次错误颜色生成后会持续 `ttl_frames_base + [0, ttl_frames_random]` 个发布周期，过期后仅在再次可见时重判。
6. `position_noise.normal` 当前按“每个 cone 首次采样一次 map 坐标系 xyz 高斯偏移，之后保持不变”实现，并在所有其他噪声处理之后叠加。
7. `lidar.fov_deg` 按 atan2 主值域判断，区间不跨 ±180°。
8. `crop_mode: rectangle` 仅在 xy 平面判断（`0 ≤ x ≤ length` 且 `|y| ≤ width/2`），z 不参与裁剪。

---

## 8. 后续扩展建议

1. 在 `clutter_noise` 中继续扩展更多杂桶生成模式，例如整视野随机撒点、固定假地图等。
2. 为 `UpdateOp` 增加“变更原因”或“来源阶段”字段，便于调试。
3. 若未来出现多节点并发读写需求，可考虑将图存储抽为独立线程安全组件。
