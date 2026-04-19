# lidar_output 接口说明（基于 src/lidar_slam 当前实现）

## 1. 适用范围
- 包路径：src/lidar_slam
- 话题：/lidar_output
- 代码分支范围：当前工作区中的 lidar_slam（不含 src/new/lidar_slam）

## 2. 消息类型与字段

当前包中通过代码实际访问到的字段如下：

| 字段 | 类型（根据代码与 readme） | 说明 |
|---|---|---|
| header | std_msgs/Header | 通用头，frame_id 与 stamp 在发布前填充 |
| pose | geometry_msgs/Pose | 车辆当前位姿（由 imu_pose_.matrix 转换而来） |
| local_bounding_box_array | jsk_recognition_msgs/msg/BoundingBoxArray | 局部桩桶数组 |
| global_bounding_box_array | jsk_recognition_msgs/msg/BoundingBoxArray | 全局桩桶数组 |

说明：本仓库未包含 lidar_msgs 的 .msg 源文件，以上字段来自代码实际读写与 readme 描述。

## 3. 发布者与填充行为

/lidar_output 在当前实现中由两个模块发布：
- Localize 模块
- Record 模块（仅 localize 模式）

### 3.1 Localize 发布路径

发布器创建：
- Localize 构造中创建 /lidar_output 发布器。

字段填充规则：

| 字段 | 填充规则 | 数据来源 |
|---|---|---|
| header.frame_id | 固定为 map（构造时设置） | 常量 |
| header.stamp | 当前处理帧的 box 时间戳 | box_data_.header.stamp |
| pose | 由 imu_pose_.matrix 转为 geometry pose | Converter::GeometryPose::fromMatrix4d |
| local_bounding_box_array | 赋值为 local_box_array_ | Localize 内部缓存 |
| global_bounding_box_array | 二选一：回环后用 planning_map_，否则用当前全局地图合并结果 | planning_map_ 或 MapMan::getMergeBox(...) |

发布约束：
- 每次填充后会 notify 条件变量 cond_lidar_output，再发布 /lidar_output。
- 同时发布 /slam_status，状态值固定为 1。
- 当 if_record == false 且 Preprocess::record_cone_size_ > 0 时，Localize 会跳过本次 /lidar_output 的 publish（但仍 notify）。

### 3.2 Record::localize 发布路径

发布器创建：
- Record 构造中也创建 /lidar_output 发布器。

字段填充规则（state_ == OK 时）：

| 字段 | 填充规则 | 数据来源 |
|---|---|---|
| header.frame_id | 固定为 map | 常量 |
| header.stamp | 当前系统时间 | hpl::time::now() |
| global_bounding_box_array | 赋值为已加载/对齐后的 box_array_ | Record::loadFiles + localize 过程 |
| pose | 本路径未显式赋值 | 保持默认值或上一次值（依赖消息对象状态） |
| local_bounding_box_array | 本路径未显式赋值 | 保持默认值或上一次值（依赖消息对象状态） |

发布频率：
- OK 状态下约 1 Hz（循环内 sleep 1 秒）。

## 4. 运行模式与接口风格

### 4.1 Track record
- if_record = true。
- Record 线程走 record()，该路径不对 /lidar_output 进行常规发布。
- /lidar_output 主要来自 Localize。

### 4.2 Track localize
- if_record = false。
- Record 线程走 localize()，会发布 /lidar_output（偏地图回放语义）。
- Localize 在 record_cone_size_ 尚未建立前可能仍会发布；当 record_cone_size_ > 0 后将抑制 Localize 的 /lidar_output 发布。
- 因此存在“切换窗口”，消费者应避免把该阶段当成严格单发布源。

### 4.3 Eight / Straight / Calibrate
- 这些入口均启动 Localize 线程。
- /lidar_output 的主来源为 Localize。

## 5. 接口语义约定（建议按此消费）

- 坐标系风格：整体以 map 为主坐标系。
- 时间戳风格：
  - Localize 路径偏“传感器同步时间”（来自 box 帧时间）；
  - Record::localize 路径偏“发布时刻时间”（now）。
- 字段完整性：
  - Localize 路径字段更完整（pose/local/global 都填）；
  - Record::localize 路径重点在 global_bounding_box_array，pose/local 不保证有效。
- 有效性辅助信号：可结合 /slam_status（值为 1）判断 Localize 端输出状态。

## 6. 对接注意事项

- 若下游强依赖 pose 与 local_bounding_box_array，建议在订阅端识别来源模式，或要求只在 Localize 主路径下使用。
- 若系统运行在 Track localize，建议在下游增加字段有效性判定，避免将 Record::localize 的未填充字段作为有效输入。
- 如需严格接口一致性，建议后续统一两个发布路径的字段填充策略（至少保证 pose 与 local_bounding_box_array 的定义一致）。

## 7. 代码依据（便于追溯）

- Localize 发布与字段赋值：src/lidar_slam/src/slam/Localize.cc
- Record localize 发布与字段赋值：src/lidar_slam/src/slam/Record.cc
- 运行模式切换：src/lidar_slam/apps/Track.cpp
- readme 中消息描述：src/lidar_slam/readme.md
