# 设计记录：建图/定位双模式（track_mode）

- 状态：已落地（2026-08）
- 关联：[随机发车位姿](random-start-pose.md)、[坐标系](coordinate-system.md)、[TrackProvider 设计](track-provider-plan.md)
- 需求：模拟真车 lidar_slam 的 `record`（建图）/ `localize`（定位）双模式，让随机化发车位姿能真正测出"定位是否能在非原点起步下正常工作"。

## 1. 真车语义

| | 真车（lidar_slam） | 仿真对应 |
|---|---|---|
| **TrackA（record/建图）** | 首次上电，惯导位置 = map 原点，建图并保存「图 + 起点」 | map 原点锚定**本次实际发车位姿**（有效 `start_pose`），车永远在 map 原点 (0,0) |
| **TrackB（localize/定位）** | 加载已存图，用"两次起点的差"算桥接变换，车在已存 map 系里有非零初位姿 | map 原点锚定**track.json 蓝图 `start_pose`**（真实起点），随机化偏移量显现在 map 系 |

## 2. 核心：map 锚点与车摆位解耦

`start_pose` 此前一个值身兼两职，随机化后两者被绑在一起：

- **车摆位**（spawn / 动力学 reset）→ `GetStartPose`，始终用有效值（launch.yaml 覆盖 > 蓝图）。**不变**。
- **map 原点**（world→map 变换）→ 按模式分流：

| 模式 | map 锚点 | 效果 |
|---|---|---|
| `track_a` | `start_pose_world_`（有效值） | map 原点跟随随机发车位姿，车在 map 原点 |
| `track_b` | `Apply(t_world_track_, start_pose_track_)`（蓝图） | map 原点固定在真实起点，车的随机偏移量显现在 map 系 |

## 3. 配置

- **用户配置**（launch.yaml）：

  ```yaml
  track:
    track_mode: track_a   # track_a=建图（缺省）；track_b=定位
  ```

- **系统配置**：无（模式为每次运行意图，属用户配置）。
- **fail-fast**：`track_b` 要求 track.json 提供蓝图 `start_pose`，缺失时 `TrackProvider::Load()` 直接返回错误。
- 未知取值静默回退 `track_a`（TrackProvider 无日志设施，且取值来自 GUI 二选一单选按钮）。

## 4. 下游影响

map 原点的所有消费方（`TFPubNode` / `CurrentPosePubNode` / `GroundTruthPubNode` / `PlanningSimulatorNode` / `FinalWaypointsPubNode`）都经 `GetTransform(Map, World)` / `GetCones(Map)` 走 `t_world_map_`，因此**模式切换只改 TrackProvider 一处，下游零改动**。

## 5. 使用示例

```bash
# GUI：TrackModeGroupBox 选 TrackB → （可选）点「随机初始化位姿」→ StartSim
# headless：在 launch.yaml 写 track.track_mode: track_b 后启动
```

## 6. 全局 RESET（已落地）

车辆状态机进入 `INITIALIZING`（首次启动 + 每次 RESET）时，全系统重读 launch.yaml：

- **信号**：`/core/racecar_state` = `"INITIALIZING"`（`RacecarStateNode` 发布）。
- **机制**：`ManagedNode` 基类订阅该话题，命中 `INITIALIZING` 触发 `virtual OnReset()`（默认空），需要重读的节点覆写之。
- **消费方**：

| 消费方 | OnReset 动作 |
|---|---|
| `RacecarCorePlugin`（gz 插件） | `OnInitialize` 重跑 `LoadInitialDynamics()`（车摆位） |
| `TFPubNode` | 重跑 `LoadWorldToMap()` + 重发 `/tf_static`（world→map） |
| `CurrentPosePubNode` | 重跑 `SimToMapTransform()` |
| `GroundTruthPubNode` | 重跑 `LoadTrackData()` |
| `PlanningSimulatorNode` | 重跑 `LoadWorldToMapTransform()` |
| `FinalWaypointsPubNode` | 重跑 `LoadCenterline()` |

- **模式语义**：TrackB 下重读结果不变（map 锚点固定蓝图）；TrackA 下 map 原点跟随新车位。
- **已知限制**：`/tf_static` 的 world→map 用 `transient_local` 重发，对新订阅者立即生效；长驻订阅者的 tf2 静态缓冲（静态帧"不可变"假设）可能不覆盖已缓存的 world→map，需重启 RViz/算法节点才看到新 map 原点。
- **首次启动双重加载**：`INITIALIZING` 首次启动也触发 `OnReset`，与构造函数加载重复（幂等、值相同），无害。

