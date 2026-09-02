# 设计记录：建图/定位双模式（track_mode）与 map 锚点固定

- 状态：已落地并演进（2026-08）
- 关联：[随机发车位姿](random-start-pose.md)、[坐标系](coordinate-system.md)、[TrackProvider 设计](track-provider-plan.md)
- 需求：模拟真车 lidar_slam 的 `record`（建图）/ `localize`（定位）双模式，让随机化发车位姿能真正测出"定位是否能在非原点起步下正常工作"。

## 1. 演进记录

- **v1（2026-08-13）**：track_mode 按模式分流 map 锚点——TrackA 用有效 start_pose（map 原点跟随随机发车位姿），TrackB 用蓝图 start_pose；全局 RESET 时各节点重读 launch.yaml/TrackProvider，/tf_static 重发。
- **v2（2026-08-15，当前）**：**map 锚点固定为 track.json 蓝图 start_pose**（真实起点），不再随 track_mode / 随机化变化。track_mode 保留，职责收敛为**只影响 `/lidar_output` 的输出形态**。/tf_static 回退为启动时发布一次，RESET 不重发；除车摆位（RacecarCorePlugin）外，各节点的 RESET 重读钩子已删除（map 系数据恒定，重读无意义）。

## 2. 当前语义

| | 真车（lidar_slam） | 仿真对应 |
|---|---|---|
| **TrackA（record/建图）** | 首次上电，惯导位置 = map 原点，建图并保存「图 + 起点」 | `/lidar_output` 增量建图：锥桶可见才入图，模拟建图过程 |
| **TrackB（localize/定位）** | 加载已存图，用"两次起点的差"算桥接变换，车在已存 map 系里有非零初位姿 | `/lidar_output` 启动时一次性输出全量全局图（map 系）+ 一次性位置噪声，之后恒定 |

**map 原点与车摆位解耦**：

- **车摆位**（spawn / 动力学 reset）→ `GetStartPose`，始终用有效值（launch.yaml 覆盖 > 蓝图），可被随机化。**不变**。
- **map 原点**（world→map 变换）→ 恒为 `Apply(t_world_track_, start_pose_track_)`（蓝图），**与模式无关**。随机化偏移量恒显现在 map 系，供定位测试。

## 3. 配置

- **用户配置**（launch.yaml）：

  ```yaml
  track:
    track_mode: track_a   # track_a=建图（缺省）；track_b=定位
  ```

- **系统配置**：`has_core/config/lidar_output_pub.yaml` 的 `position_noise` 段——TrackB 全局图的一次性位置噪声参数（`mode`/`seed`/`stddev`），seed ≥ 0 时噪声可复现（A/B 对比）。
- **fail-fast**：map 锚点必需蓝图 `start_pose`，track.json 缺失时 `TrackProvider::Load()` 直接返回错误。
- 未知取值静默回退 `track_a`（TrackProvider 无日志设施，且取值来自 GUI 二选一单选按钮）。

## 4. 下游影响

- **map 原点**：所有消费方（`TFPubNode` / `CurrentPosePubNode` / `GroundTruthPubNode` / `PlanningSimulatorNode` / `FinalWaypointsPubNode` / `LidarOutputPubNode`）都经 `GetTransform(Map, World)` / `GetCones(Map)` 走 `t_world_map_`；锚点固定后这些数据**恒定**，相关节点的 RESET 重读钩子（OnReset）已删除。
- **/tf_static**：启动时发布一次（world→map + base_link→lidar 等），RESET/随机化后**不重发**（map 原点不变）。
- **/lidar_output**（`LidarOutputPubNode`）：
  - TrackA：走 `LidarOutputMapProcessor` 增量建图（可见裁减 + 杂桶/颜色/位置噪声 + 首次可见入图），RESET 清空重建；
  - TrackB：跳过增量管线，启动时从 TrackProvider 读全量 map 系锥桶，施加一次性高斯位置噪声（`common::SeedableGaussian`，per-cone 固定偏移，seed 可复现），RESET 不清空（全局图固定）。

## 5. 使用示例

```bash
# GUI：TrackModeGroupBox 选 TrackB → （可选）点「随机初始化位姿」→ StartSim
# headless：在 launch.yaml 写 track.track_mode: track_b 后启动
```

## 6. 全局 RESET（保留，语义收敛）

车辆状态机进入 `INITIALIZING`（首次启动 + 每次 RESET）时：

- **信号**：`/core/racecar_state` = `"INITIALIZING"`（`RacecarStateNode` 发布）。
- **机制**：`ManagedNode` 基类订阅该话题，命中 `INITIALIZING` 触发 `virtual OnReset()`（默认空），需要重读的节点覆写之。
- **当前消费方**：`RacecarCorePlugin`（gz 插件）`OnInitialize` 重跑 `LoadInitialDynamics()`（车摆位）——**唯一仍在用的 OnReset 覆写**。
- **模式语义**：map 锚点恒定（蓝图），TrackB 下 `/lidar_output` 全局图在 RESET 后保持不变；TrackA 下 `/lidar_output` 增量图照旧清空重建（经 `/core/racecar_event`）。
- **首次启动双重加载**：`INITIALIZING` 首次启动也触发 `OnReset`，与构造函数加载重复（幂等、值相同），无害。
