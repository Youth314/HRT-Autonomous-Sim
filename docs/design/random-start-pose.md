# 设计记录：随机发车位姿（randomize_start_pose）

- 状态：已落地（2026-08-12）
- 关联：[TrackProvider 设计](track-provider-plan.md)、[坐标系](coordinate-system.md)、[启动链路](../guides/launch-chain.md)
- 需求：发车位姿随机化，覆盖两种场景
  1. **GUI**：rqt「随机初始化位姿」按钮，每点一次随机一次；
  2. **无头自动化测试**：agent 以命令触发，然后启动仿真。

## 1. 核心架构：写 launch.yaml 一个点，下游全统一

发车位姿的消费方有两类，但都只认 `${HPS_CONFIG_DIR}/launch.yaml` 的 `track.start_pose`：

| 消费方 | 读取方式 |
|---|---|
| `load_racecar.launch.py`（spawn） | 直接读 launch.yaml |
| `RacecarCorePlugin`（控制器初态）+ TF/真值各节点（map 原点等） | 经 `TrackProvider`（内部读 launch.yaml 覆盖） |

因此随机化的正确做法是**覆写 launch.yaml 的 `track.start_pose`**：spawn 与 TrackProvider 读同一文件，值必然一致，下游零改动。承担者是 hps_core 新增的 `randomize_start_pose_node`。

```
randomize_start_pose_node（/randomize_start_pose 服务）
  │  base = TrackProvider.GetBlueprintStartPose()（track.json 蓝图，稳定基准）
  │  ranges = hps_core/config/start_pose_random.yaml
  │  车体系采样(lateral/longitudinal/yaw) → world 位姿
  ▼
覆写 launch.yaml 的 track.start_pose
  ▼
load_racecar（spawn）/ TrackProvider（控制器、map 原点）→ 读同一文件
```

## 2. 蓝图 vs 有效 start_pose（TrackProvider 语义）

`TrackProvider::Load()` 的裁决始终是：**launch.yaml 显式 `track.start_pose`（覆盖）> track.json 蓝图**。随机化只改 launch.yaml，**track.json 蓝图永不被改动**。两者分工：

- **有效位姿**（`GetStartPose`）：仿真实际用的真值。随机化后 = launch.yaml 里的随机值（车真的落在那里，map 原点跟随）。所有消费端都走它。
- **蓝图位姿**（`GetBlueprintStartPose`，新增）：track.json 原始值，作为**随机化的圆心**。

**为什么随机化必须以蓝图为基准、而非"当前 launch.yaml 值"**：若以当前值为基准，第一次随机覆写 launch.yaml 后，第二次的基准就成了第一次的结果——随机游走漂移，固定 seed 也无法复现。以蓝图为圆心后，每次都在同一点附近采样，固定 seed 三次调用结果一致。

新增的 `HasBlueprintStartPose()` / `GetBlueprintStartPose(Frame)` 把"读 track.json"留在 TrackProvider 内部，符合"C++ 不得自行解析 track.json"的硬性规则。

## 3. 为什么不做"启动时自动随机化"（launch 屏障的教训）

最初设想"路径一"：hps_core.launch.py 先起节点，再用 OpaqueFunction 阻塞调服务，保证 spawn 前写盘。**实测在 Humble 行不通**：

1. **OpaqueFunction 不支持 async**（`execute` 直接把返回值当动作列表迭代，返回协程即报 `'coroutine' object is not iterable`）；
2. **同步阻塞会饿死事件循环**：`subprocess.run` 卡住 launch 的 asyncio 事件循环，此前入队的 Node 动作（randomize 节点）进程永远起不来，服务不可达 → 实测重试 10 次全部超时后 fail-fast 关停；
3. **自定义 async Action 也无法拦截**：launch 的 `visit()` 同步一次性遍历所有动作，进程并发拉起，写盘与消费端读取仍是竞态。

结论：**launch 内没有可靠的"先写盘再放行"屏障**。随机化必须**先于 launch 完成**，由调用方显式触发（GUI 按钮 / agent 命令），sim 启动时读到的必然是随机值。

## 4. 触发方式与节点生命周期

| 模式 | 节点来源 | 触发 |
|---|---|---|
| GUI（`hps run`） | `launch_hps.launch.py` 以 `IfCondition(use_gui)` 会话级常驻 | rqt 按钮每点一次调一次 `/randomize_start_pose` |
| Headless（`hps run --gui false`） | **不自动起**，agent 按需 | `ros2 run hps_core randomize_start_pose_node --ros-args -p randomize_on_start:=true`（一次性随机化后退出） |

headless 不常驻的原因：若 launch_hps 两模式都起节点，而 agent 又自己起 `--once` 节点，同一服务名会出现两个 server，RMW 层冲突。"谁需要谁起"。

GUI 按钮响应后会把服务返回的位姿注册进 `current_config`，保证 StartSim 落盘与本次随机一致。

## 5. 配置

- **用户配置**（launch.yaml，每次运行意图）：

  ```yaml
  track:
    start_pose_random:
      enabled: false   # 预留；当前随机化由按钮/命令显式触发，launch 侧不消费
      seed: -1         # >=0 可复现（同一基准下序列固定）；-1/缺省 时间播种
  ```

- **系统配置**（`hps_core/config/start_pose_random.yaml`，只读采样参数，GUI「配置」按钮打开）：

  ```yaml
  lateral_range: [-1.5, 1.5]        # 车体系横向（垂直车头，+左），米
  longitudinal_range: [-1.0, 1.0]   # 车体系纵向（沿车头，+前），米
  yaw_range: [-0.2, 0.2]            # 航向抖动，弧度
  ```

## 6. 使用示例

```bash
# GUI：hps run → 勾选...（点击「随机初始化位姿」按钮）→ StartSim

# Headless 自动化
source scripts/setup.sh
ros2 run hps_core randomize_start_pose_node --ros-args -p randomize_on_start:=true
hps run --gui false

# 或固定 seed 复现
# 在 launch.yaml 写 track.start_pose_random.seed: 42 后执行上面两条命令
```

## 7. 验证要点

- 服务覆写 launch.yaml 的 `track.start_pose` 正确；固定 seed 多次调用结果一致，`-1` 每次不同且都围绕蓝图（无漂移）；
- `--once` 模式随机化后 exit 0 干净退出（延迟 shutdown，避免 spin 前 context 失效崩溃）；
- headless 全链路：随机化后启动，`/tf_static` 的 world→map 平移 == launch.yaml 的 `track.start_pose`（TrackProvider 读到随机值）。
