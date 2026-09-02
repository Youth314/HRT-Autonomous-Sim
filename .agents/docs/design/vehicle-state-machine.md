# 设计决策：车辆状态机补全（完赛检测 / EBS 触发 / 通用制动路径）

- 状态：已实施（2026-08），遗留待办见文末
- 相关代码：`has_core/RacecarStateMachine`（决策层）、`has_gazebo/RacecarCorePlugin`（执行层）、`RacecarController`（通用制动）、`has_rqt_launch/control_panel`（GUI）

## 1. 架构：决策在 core、执行在插件

车辆状态机是「事件/状态双通道」的两段式设计（现状沿用）：

```text
事件源（两类，均发到 /sim 或 /core 事件通道）：
  - 物理事实 -> Gazebo 插件：LOADED / INITIALIZED（既有）、COMPLETE / EBS_TRIGGERED（本次新增）
  - 人机操作 -> rqt 面板：START / RESET（既有，Go/Reset 按钮）、EBS_TRIGGERED（本次新增按钮）
        │  /sim/racecar_event ──bridge──► /core/racecar_event
        ▼
RacecarStateNode（has_core，决策）
  RacecarStateMachine：UNLOADED → INITIALIZING → READY → DRIVING → COMPLETED / EBS
        │  /core/racecar_state ──bridge──► (gz) /core/racecar_state
        ▼
RacecarCorePlugin（has_gazebo，执行）
  UNLOADED: 持续发 LOADED；INITIALIZING: 初始化/回位/发 INITIALIZED
  READY: 待命；DRIVING: 每帧推进仿真 + 赛道检测（完赛/偏离）
  COMPLETED / EBS: 进入通用制动模式（本次补齐）
```

原则：**状态决策在 ROS core 层，状态执行在 Gazebo 插件层**；事件源只分「物理事实」与「人机操作」两类，新增触发源按此归类即可。

## 2. 通用制动路径（RacecarController）

需求：刹车与加速/减速**平级**，不是补丁式覆盖命令。三条纵向行为统一由「命令模式」驱动：

- `ControlCommand` 新增 `CommandMode`（`kDrive` / `kBrake`）与 `brake_deceleration`；
- `RacecarController` 新增控制模式仲裁（`ControlMode::kDrive / kBrake`）与请求通道
  `Brake(decel)` / `ReleaseBrake()`（与 `SetControlCmd` 平级）：
  - `kDrive`：驾驶命令经命令延迟线生效（原有路径）；
  - `kBrake`：生成制动命令（目标速度 0 + 制动减速度 + 转向零阶保持），**不过命令延迟线**
    ——紧急制动是独立于驾驶命令链的安全通道（真实 VCU 语义）；
  - `Reset()` 自动清回 `kDrive`（与「复位清空命令」一致）。
- 各整车模型纵向执行器按模式分流（`PacejkaFourWheelModel` 的轮速斜坡、`DynamicBicycleModel`
  的 velocity 换算）：`kBrake` 目标速度 0、减速度上限取制动请求；加速/减速仍按目标速度差
  与模型参数限幅。`NeuralModel` 为黑盒不感知模式（制动时收到目标速度 0 的命令）。

## 3. 完赛检测（RacecarCorePlugin，占位算法）

- 数据：`TrackProvider::SampleCenterLine(1.0m, World)`（track.json 唯一信源），
  INITIALIZING 重置检测状态；无中线时优雅降级（检测禁用并告警）。
- 判定（每帧，仅 DRIVING）：最近采样点弧长 `s` 出现**负大跳变**（`Δs < -总长/2`，
  即跨过起点/终点线回绕），附加条件：车辆正在前进（排除倒车跨线）、回绕位置距
  起点线（s=0 采样点）在 `finish.start_line_radius_m` 内；回绕计数达到
  `finish.lap_count` 发布 `COMPLETE`（触发标志防状态传播期间重复发布）。
- 性能：采样间距 1m，闭环赛道约数百点，每帧线性扫描开销可忽略；
- **逐圈进度外发**：每次回绕成功即发布 `/sim/racecar_lap`（`gz.msgs.Int32` ↔
  `std_msgs/Int32` 标准类型桥接，值为已完成圈数）；`ResetDetectionState`（RESET/首启）
  时发布 0。GUI 与未来的统计节点直接订阅该数据话题，无需自行计数。

> **TODO（占位算法）**：回绕判定仅满足「完成闭环」的最简语义，后续替换为正式完赛
> 判定算法（如终点线跨越 + 累计进度约束），届时同步更新本文档与本节的配置键。

## 4. EBS 触发（两源）

| 触发源 | 判定 | 配置 |
|---|---|---|
| 手动按钮（rqt） | 面板 EBS 按钮，仅 DRIVING 可用，发布 `EBS_TRIGGERED` | 无（人触发） |
| 偏离赛道（插件） | 距中线最近点距离 > `off_track_threshold_m` 且持续 `off_track_hysteresis_s`（防抖） | 开关/阈值 GUI 可配；防抖时长硬编码 |

进入 `EBS` 状态后 `OnEBS()` 每帧调用 `controller->Brake(ebs.deceleration_mps2)`（幂等）；
`COMPLETED` 同理用 `completed.deceleration_mps2`（平稳停车，小于 EBS）。

## 5. launch.yaml 配置节（用户配置，经 LaunchConfig 读取）

仅以下三项经 GUI / launch.yaml 可配（rqt 面板「车辆状态机」配置组，注册于
`has_rqt_launch/config_specs.py` 的 `WIDGET_SPECS`）：

```yaml
vehicle_state:
  finish:
    lap_count: 1                 # 完赛圈数（闭环回绕计数阈值）
  ebs:
    off_track_enabled: true      # 偏离赛道触发 EBS 开关
    off_track_threshold_m: 5.0   # 偏离阈值（距赛道中线最近距离）
```

其余参数**硬编码**于 `RacecarCorePlugin::VehicleStateConfig` 默认值（不读配置）：

| 参数 | 硬编码值 | 语义 |
|---|---|---|
| `finish.start_line_radius_m` | 10.0 | 回绕判定：距起点/终点线半径限（防误判） |
| `ebs.off_track_hysteresis_s` | 0.1 | 持续超阈值时长（防抖） |
| `ebs.deceleration_mps2` | 12.0 | 紧急制动减速度 |
| `completed.deceleration_mps2` | 4.0 | 完赛平稳停车减速度 |

- 缺键/读失败回退上述默认值，老 launch.yaml 无缝兼容；
- 配置属于**用户配置**（`${HAS_CONFIG_DIR}/launch.yaml`），不落入包内系统配置；
- 新增可配项流程：`.ui` 加控件 → `config_specs.py` 注册一行（点路径 key）→
  `LoadVehicleStateConfig` 加一行读取。

## 6. 状态消息设计（双通道）

跨桥 contract 与层内富消息分离：

```text
/core/racecar_state        std_msgs/String（状态名）        → ros_gz_bridge → Gz 插件
/core/racecar_state/info   has_msgs/RacecarStateInfo        → rqt 面板 / 未来统计节点（不跨桥）
```

- 为什么跨桥只能用 String：`ros_gz_bridge/mappings.py` 的 `std_msgs` 家族仅支持
  Bool/ColorRGBA/Empty/Float32/Float64/Header/Int32/UInt32/String/StringVec 十个类型，
  自定义消息（has_msgs）在 gz 侧无对应 protobuf，bridge 拒绝——跨桥话题必须用标准类型；
- `RacecarStateInfo.msg`（has_msgs，层内消息仓库）：

  ```text
  builtin_interfaces/Time stamp          # 本条消息时刻（sim 时间）
  string state                           # 当前状态（与 /core/racecar_state 文本一致）
  string previous_state                  # 上一状态
  string trigger_event                   # 触发本次切换的事件名（START/COMPLETE/...）
  ```

- 发布策略：状态切换时发布；QoS `transient_local`（后加入的订阅者立即收到最新状态，
  无需等下一次切换）；
- **规则：富消息不桥接**。若未来 Gz 侧插件需要更多状态侧数据，先讨论方案
  （如插件独立订阅某标准类型话题），不在 bridge 上打补丁；
- `has_msgs` 定位：层内通信消息仓库（`RacecarStateInfo` + 将来的 `RacecarStats`）。

## 7. rqt GUI 对接约定（编写 .ui 时的参考）

控制面板与配置页均基于 Qt Designer 的 `has_launch.ui`，`has build` 经 `tools/ui2py.py`
重新生成 `ui/has_launch_ui.py`。分工：**UI 文件由人工编写，接线（连接信号/注册配置）
在 Python 插件内完成**。

### 6.1 状态控制按钮（control_panel.py 显式接线）

按 `objectName` 命名后，在 `connect_control_signals` 中显式 `clicked.connect(...)`。
现有约定：`ResetButton` / `GoButton`、`EBSButton`。按钮可用性与状态联动在
`_on_racecar_state_ui` 中维护（Go: READY；Reset: DRIVING/EBS/COMPLETED；EBS: DRIVING）。

### 6.2 配置项（config_specs.py 注册表驱动）

在 `has_launch.ui` 中拖入控件（CheckBox / SpinBox）后，在 `config_specs.py` 的
`WIDGET_SPECS` 加一行即可，信号接线 / start.yaml 加载 / current_config 构建 /
QSettings 保存恢复 / 迁移全部自动完成：

```python
WidgetSpec('vehicle_state.finish.lap_count', 'FinishLapCountSpinBox', 'value', 1),
```

- `key` 支持**点路径嵌套键**（`vehicle_state.finish.lap_count` 对应 launch.yaml 的
  `vehicle_state: {finish: {lap_count: ...}}`），嵌套读写与 QSettings 键转换由
  `config_controller.py` 的 `nested_get / nested_set / nested_key` 处理；
- `attr` 必须是控件在 ui 对象上的属性名（objectName）；
- 新增配置项默认值应同时写入本文档第 5 节与 C++ 读取处的回退值。

## 8. 赛道统计接口设计（预留，待实现）

目标：圈速、总用时、撞桶数等在 GUI 显示。**前后端只经话题解耦**（GUI 只订阅显示，
统计逻辑独立聚合，可随时替换/增删显示项）。数据源全部现有：

```text
/core/racecar_state     状态流：统计节点据此跟踪 START/COMPLETE 切换时刻
/core/racecar_event     事件流：rqt 发 START/RESET，插件发 COMPLETE
/sim/racecar_lap        圈数数据（插件在回绕变化/复位时发布，Int32）
/sim/cone_collision     撞桶事件流：ConeContactPlugin（每桶首次接触报一次）
        ▼ 订阅（未来实现 RacecarStatsNode，has_core 新节点，零侵入）
/core/racecar_stats     has_msgs 自定义消息，周期发布（如 1Hz 或状态变化时）
        ▼ 订阅（只读显示）
rqt 控制面板「统计」StatisticsGroupBox（.ui 已预留占位，未接线）
```

消息草案（落 has_msgs 时启用 `rosidl_generate_interfaces`）：

```text
# RacecarStats.msg
builtin_interfaces/Time stamp
uint32   lap_count            # 已完成圈数
duration last_lap_time        # 上一圈用时（0 = 尚未完赛）
duration total_time           # 自 START 起总用时
uint32   cone_hits            # 本场累计撞桶数
uint32   cone_hits_last_lap   # 上一圈撞桶数
```

注意：`/core/racecar_state` 必须保持 `std_msgs/String`（ros_gz_bridge 只支持标准
消息类型映射），富消息只走 ROS 内部话题，不进 bridge。

## 9. 遗留待办

- [ ] 完赛判定：回绕占位算法替换为正式算法（终点线跨越 + 进度约束）；
- [ ] 赛道统计：实现 `RacecarStatsNode` + `RacecarStats.msg` + GUI 显示接线；
- [ ] 状态机加固（非法事件告警日志、状态变更时间戳）——已排期，另行实施；
- [ ] NeuralModel 制动通道（当前黑盒仅收到目标速度 0 的命令）。