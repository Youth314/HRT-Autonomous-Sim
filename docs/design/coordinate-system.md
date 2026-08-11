# 设计决策：车辆坐标系系统

- 状态：已实施（2026-08）
- 相关代码：`hps_description/config/racecar.yaml`（唯一真源）、`hps_description/xacro/racecar/racecar.sdf.xacro`、`hps_gazebo` 的 `RacecarCorePlugin`、`hps_core` 的 `TFPubNode` / `RacecarMeshPubNode` / `lidar_output_pub` / `sense_cone_bbox`

## 约定：坐标系是平等关系，"原点"只是约定

所有坐标系之间都是**平等**的相对变换关系，不存在绝对的"根"。本系统以**车辆 CG（chassis 原点，ROS TF 中命名为 `base_link`）** 作为构建车辆局部坐标系的**约定参考**——仅因为车辆内部结构（轮子、传感器、碰撞体、视觉模型）都以它为参照最自然，不代表它是坐标系的"源头"。

## 局部坐标模型（CG/base_link 为参考）

约定：**x 前、y 左、z 上**（REP-103 车体系）；roll/pitch/yaw 绕 x/y/z。

| 部件 | 相对 CG/base_link 位姿 | 配置来源 |
|---|---|---|
| 前轴 | x = +0.819 m（cog_to_front_axle） | `racecar.yaml geometry` |
| 后轴 | x = -0.711 m（cog_to_rear_axle） | 同上 |
| 轮距 | 左右 ±0.7 m（track_width/2） | 同上 |
| 轮心 z | 0.0 m（wheel_center_z） | 同上 |
| 轮半径 | 0.2525 m | 同上 |
| 前轮 lf/rf | (front_axle_x, ±half_track, wheel_center_z) | xacro 由 geometry 拼装 |
| 后轮 lb/rb | (-rear_axle_x, ±half_track, wheel_center_z) | 同上 |
| 车身包络碰撞盒 | (0.35, 0, 0.1)（body_collision_pose） | `racecar.yaml geometry` |
| 激光雷达 | (0.08, -0.03, 0.5, 0, 0, 0)（sensors.lidar） | `racecar.yaml sensors` |
| odom / INS | CG 原点（无需挂载） | — |
| 视觉模型（dae） | 底盘 mesh 原点 = CG；四轮随轮 link（**手调对齐，勿改**） | — |

> 注：`sensors.lidar` 的 x/y 对齐 `others/lidar_slam` 的 `imu_to_lidar` 真车标定（`x:0.03` 右、`y:0.08` 前，车体系前y右x上z，见 `config/Track.yaml`），换算到本系统 x前y左z上 即 `(0.08, -0.03)`；z 沿用原挂载高度 0.5（lidar_slam 仅二维标定，无 z 信息）。

> IMU 物理传感器已删除（2026-08）：幽灵车下角速度/加速度恒 0，无实际意义且全局无消费者；将来算法若需要 IMU 类数据，走 hps_core 合成路线（仿 `INSOutputPubNode` 从 odom 派生）。

> 注：`INSOutputPubNode` 合成的 `/INSOutput` 消息**内部各字段的坐标系/单位/符号**（角速度=IMU壳系 deg/s、线速度=NED、航向=罗盘度）不在此处约定的车体系/地图系内——它们按硬件 PDF 约定，详见 [ins-output-data-interface.md](ins-output-data-interface.md)。

## 全局约定：map 原点 = INS(base_link/CG) 发车时刻

- **INS == base_link == odom == CG**：HPS 无物理 INS 传感器（物理 IMU 已删），`INSOutputPubNode` 从 `/sim/odom` 合成、无独立挂载，故三者同点（CG 模型原点），不存在挂载偏移。
- **map 坐标系**：原点 = INS（base_link/CG）在**发车时刻**的位置（即 start_pose）；方向约定 **x 右、y 前、z 上**（REP-103）。map 是**固定**坐标系，车开动后 map 不动，只有 base_link 相对 map 移动。
- 实现：`t_world_map_ = TransformFromPose(start_pose) ∘ R(-90°)`（TrackProvider），把 track 的 +x（车前）旋转到 map 的 +y（前）。
- 因此在发车时刻 `base_link` 在 map 中 = **(0, 0, 0, yaw +90°)**（base_link +x 前 → map +y 前）。

## TF 树

```
world ──静态 start_pose──→ map ──动态 Inverse(world↔map)·odom──→ base_link ──静态 sensors.lidar──→ lidar ──静态 identity──→ racecar/chassis/gpu_lidar(点云)
```

- `world → map`：静态，来自 TrackProvider（`t_world_map_`，map 原点 = INS 发车时刻），由 `TFPubNode::LoadWorldToMap` / `appendWorldToMapFromLaunch` 发布
- `map → base_link`：动态，odom（world 系 CG 位姿）经 `Inverse(world_to_map_)` 转成 **map 系**后发布（`TFPubNode::appendMapToBaseLinkFromOdom`），发车时为 (0,0,0,+90°)
- `base_link → lidar`：静态，挂载来自 `racecar.yaml sensors.lidar`（`TFPubNode::AppendBaseLinkToLidar`）
- `lidar → racecar/chassis/gpu_lidar`：静态 identity（`tf.yaml`），作为点云 frame 别名

> 注：`map → base_link` 曾误用 odom 的 **world 系**位姿直接发布（2026-08 修复），导致 TF 树把 base_link 平移 start_pose 并旋转约 -93°；因当时无消费者使用该 TF 链路而未被发现。现改为与 `CurrentPosePubNode` / `PlanningSimulatorNode` 一致的 world→map 换算。

## 唯一真源与同步机制

**原则：同步不是"拷贝分发"，而是"所有人读同一份文件"——不存在副本，就没有漂移。**

`racecar.yaml`（system config，运行时只读）是车辆局部坐标的唯一真源：

| 消费端 | 同步方式 |
|---|---|
| `racecar.sdf.xacro` | 启动时由 `load_racecar.launch.py` 传入 `config_file` 直读，生成 SDF |
| `RacecarCorePlugin`（hps_gazebo） | 经 SDF 读取（xacro 将 geometry 注入为 `<COG_to_front_axle>` 等 SDF 参数）——SDF 是派生物，每次 launch 重新生成，同源无漂移 |
| `RacecarMeshPubNode` | 运行时 `ManagedNode::LoadPackageYaml("hps_description", "racecar.yaml")` 直读 `geometry` |
| `TFPubNode` | 运行时 `LoadPackageYaml` 直读 `sensors.lidar` 生成 `base_link→lidar` 静态 TF |
| `lidar_output_pub` / `sense_cone_bbox` | 运行时 `LoadPackageYaml` 直读 `sensors.lidar`（其本地 yaml 只保留 `fov_deg`/`range_max` 等感知仿真参数，不含挂载） |

**防漂移护栏**：`hps build` 全量构建时执行 `src/tools/vehicle/validate_vehicle_config.py`——校验 `geometry`/`sensors` 结构合法，且感知层 yaml 不得残留 `lidar.mount` 副本。

## 感知层"错位标定"（未来，未实施）

若将来需要"感知假设的雷达位置 ≠ 物理位置"的标定错位测试，应在感知节点本地 yaml 增加**可选偏移**（真源挂载 + 偏移覆盖），而非复制挂载——保持唯一真源不变。

## 物理引擎结论（2026-08）

物理引擎为 **dartsim**（默认）。曾尝试用插件级 `<engine>` 强制加载 bullet（gz-physics5），实测与"幽灵车 + contact sensor"架构根本性不兼容（位姿写回被静默丢弃、contact 特征缺失、`<gravity>` 被忽略）后回退 DART。完整推导见 [cone-collision-detection.md](cone-collision-detection.md)；`base.sdf.xacro` 的 `<engine>` 块已移除。注：`<kinematic>` 标签在 Fortress 整条链路为 no-op（2026-08 沙盒实证），已从 racecar.sdf.xacro 删除，不影响任何行为。

## 待办与挂起

- **全局坐标系深审**（挂起）：`map→base_link` 已修复为 map 系位姿；后续深审各节点 map/world 语义是否仍有遗漏（当前 planning / current_pose / final_waypoints 均经 TrackProvider 自换算，已核对一致）。
- **雷达传感器参数**（挂起）：`racecar.yaml lidar` 段的扫描/量程/噪声参数对标 AT128 的调整与垂直密度降配。
- 视觉模型（dae）四轮/车身相对位置为手调结果，**保持不动**；其位置由 geometry 驱动，几何改动会连带移动车轮。
