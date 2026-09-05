# 无头自动化仿真验证指南

用无 GUI 的 Gazebo server 完成"实现 → 构建 → 运行 → 验证 → 清理"的闭环，供脚本/AI 重复使用。适用场景：验证话题时间戳语义（如统一延迟机制）、跑通整条启动链路、headless 回归测试。与 [碰撞调试指南](collision-debug.md)（Gazebo 命令行调试）、[仿真性能监测指南](sim-monitoring.md)（RTF 基准）互补，本文聚焦**可重复的自动化流程本身**。

## 1. 环境准备

```bash
# 一次性：注册 has 命令 + 设置 HAS_WS_PATH / HAS_CONFIG_DIR / HAS_LOG_DIR
source scripts/setup.sh

# 环境自检（应当看到 ros2/gz/ign 均可执行，HAS_CONFIG_DIR 已指向 workspace/.config）
has
command -v ros2 gz ign
```

`setup.sh` 已按需 source ROS Humble 与 workspace overlay（`install/setup.bash`），无需手动再 source。前置依赖（ROS 2、Gazebo、依赖包）装好并构建过即可，本指南不额外装东西。

## 2. 临时配置目录（不污染 `.config/launch.yaml`）

验证时应使用**独立的临时 HAS_CONFIG_DIR**，避免改动或依赖用户的真实运行配置：

```bash
VERIFY_DIR="${HAS_WS_PATH}/.sim_log/verify"          # 或用 /tmp/opencode 等任意目录
mkdir -p "${VERIFY_DIR}"
```

在其中写一个最小 `launch.yaml`（无头模板）：

```yaml
# ${VERIFY_DIR}/launch.yaml
gazebo_log: true            # gz 详细日志（等价 -v 4）
gazebo_headless: true       # -s：只跑 server，不弹 GUI 窗口
gazebo_auto_run: true       # -r：启动后自动开跑，无需手动点播放
foxglove_bridge: false      # 验证场景一般不需要，省资源
planning_simulator_node: true   # 无人算法时驱动车辆沿中线行驶
track:
  name: /default/fsd_racetrack_1
ros_topics:
  /current_pose:     { enabled: true, topic_name: /current_pose,     pub_rate: 10 }
  /INSOutput:        { enabled: true, topic_name: /INSOutput,        pub_rate: 100 }
  /lidar_output:     { enabled: true, topic_name: /lidar_output,     pub_rate: 10 }
  /sense_cone_bbox:  { enabled: true, topic_name: /sense_cone_bbox,  pub_rate: 20 }
  /final_waypoints:  { enabled: true, topic_name: /final_waypoints,  pub_rate: 10 }
```

需要哪几个话题就开哪几个；`track.name` 必须是 `has_description/tracks/` 下存在的赛道（需带 `path` 中线，否则 `final_waypoints` 空转、planning_simulator 无法驱动车辆）。

## 3. 关键参数速查

| 参数 | 生效路径 | 作用 |
|---|---|---|
| `gazebo_headless` | `launch_gazebo.launch.py` | `-s` 无 GUI；`false` 时在 `$DISPLAY` 弹窗口。无 `$DISPLAY` 时自动附加 `--headless-rendering`（EGL 无头渲染，见 §8 常见问题） |
| `gazebo_auto_run` | 同上 | `-r` 启动即开跑；`false` 需手动点播放 |
| `gazebo_log` | 同上 | gz 日志等级 `-v 4`（详细）vs `-v 1`（默认） |
| `foxglove_bridge` | `has_core.launch.py` | 是否启动 foxglove bridge + mesh 节点 |
| `planning_simulator_node` | 同上 | 顶层开关，无人算法时驱动车辆 |
| `track.name` / `track.start_pose` | 同上 + xacro + TrackProvider | 赛道选择与发车位姿 |
| `track.start_pose_random.seed` | `randomize_start_pose_node` | 随机发车位姿种子（≥0 可复现，-1 时间播种），配合 §4.1 命令 |
| `ros_topics.<topic>.enabled/pub_rate/topic_name` | 同上 | 各话题节点开关/频率/话题名 |
| `terminal_log_output` | **仅 GUI 路径（rqt 插件）** | ⚠️ 无头下无效，见 §4 |
| `command_delay` | gz 插件 `RacecarCorePlugin` | 执行器命令零阶保持延迟（秒） |

## 4. 启动与日志捕获

```bash
cd "${HAS_WS_PATH}"
# 用临时配置目录启动（前台阻塞，Ctrl+C 或脚本接管）
HAS_CONFIG_DIR="${VERIFY_DIR}" has run --gui false 2>&1 \
  | tee "${HAS_LOG_DIR}/terminal_logs/terminal_$(date +%Y%m%d_%H%M%S).log"
```

**重要**：`terminal_log_output` 只在 GUI 路径（`has_rqt_launch` 插件）实现，`has run --gui false` 下**不会自动落盘**。无头时的终端日志要靠外部捕获（如上 `tee`，或脚本用 `setsid ... | tee` 后台化）。

**后台化注意**：`has` 是 shell 函数（`setup.sh` 定义），**不会被子 shell 继承**——`setsid bash -c "has run ..."` 或任何 `bash -c` 包装都会报 `has: 未找到命令`。后台化必须：
- 在已 `source scripts/setup.sh` 的**同一 shell** 内直接 `has run --gui false ... &`（进程存活于该 shell 会话）；或
- 复用 `scripts/dev_sim.sh start`（封装了后台化与日志落盘）；或
- 在新 shell 里先 `source scripts/setup.sh` 再调用。

日志/产物位置：

- 终端日志：`${HAS_LOG_DIR}/terminal_logs/terminal_<ts>.log`（由上面 `tee` 产生）
- 生成的 world：`${HAS_LOG_DIR}/generated_world.sdf`（xacro 输出，启动时覆写）
- 调试快照：`${HAS_LOG_DIR}/debug_snapshots/`（需 `control_snapshot: true`）
- gz 详细日志：随 `gazebo_log: true` 进入上述终端日志流

启动确认（另开终端，`source scripts/setup.sh` 后）：

```bash
ros2 topic list | rg 'sim/odom|current_pose|INSOutput|lidar_output|sense_cone_bbox|final_waypoints'
ros2 topic hz /sim/odom          # 车辆里程计到达即表示仿真已开跑
ros2 topic echo /sim/odom --once # 变体：首条消息即判定就绪，比 hz 更快，适合轮询探测
```

### 4.1 随机发车位姿（可选）

随机化覆写 `launch.yaml` 的 `track.start_pose`，**必须在启动仿真之前**执行（launch 内无屏障，
机制见 [docs/design/random-start-pose.md](../design/random-start-pose.md)）：

```bash
# 一次性随机化后退出（默认 seed=-1 时间播种，每次不同）
ros2 run has_core randomize_start_pose_node --ros-args -p randomize_on_start:=true

# 固定 seed 复现：先在 launch.yaml 写 track.start_pose_random.seed: 42，再执行上面命令
# 采样范围见 has_core/config/start_pose_random.yaml（GUI「配置」按钮亦打开此文件）
```

随后正常启动即可；可用 `ros2 topic echo /tf_static` 的 `world→map` 平移核对实际发车位姿。

## 5. 验证

### 5.1 时间戳类语义（示例：统一延迟机制）

配套脚本 `scripts/verify_topic_delay.py` 以参考话题（`/sim/odom`，sim 时间戳）为基准，断言"延迟话题消息 `header.stamp` 落后参考 δ"：

```bash
# 固定延迟场景：期望 200ms，容差按 2×发布周期 + 50ms 给
python3 scripts/verify_topic_delay.py --delayed /current_pose --ref /sim/odom \
  --expected-ms 200 --tolerance-ms 250 --samples 50

# 零延迟回归：确认 delay=0 时消息不再滞后（≤ 阈值）
python3 scripts/verify_topic_delay.py --delay-zero --delayed /current_pose --ref /sim/odom
```

换 `--delayed` 即可逐个话题复测；脚本输出 mean/min/max 年龄与 PASS/FAIL。

### 5.2 通用手工检查

```bash
ros2 topic hz /current_pose         # 频率不变（延迟不改变发布节奏）
ros2 topic echo /sim/world_stats --field real_time_factor --once   # 实时率参考
```

## 6. 优雅关闭

**不要**直接 `kill` gz server 进程。标准做法是请求 gz 的 `/server_control` 服务（GUI 插件 StopSim 同款机制）：

```bash
# Humble（Gazebo Fortress，ign 命令族）
ign service -s /server_control --reqtype ignition.msgs.ServerControl \
  --reptype ignition.msgs.Boolean --timeout 1000 -r 'stop: 1'

# Jazzy（Gazebo Harmonic，gz 命令族；ign/ignition.msgs 在 Jazzy 不可用）
gz service -s /server_control --reqtype gz.msgs.ServerControl \
  --reptype gz.msgs.Boolean --timeout 2000 -r 'stop: 1'
```

机制链：gz-server 优雅退出 → `gz_sim.launch.py` 的 `on_exit_shutdown: true` 触发 → launch 树连带关闭各节点。随后等待 `has run` 的前台进程退出即可。

兜底（上述超时后仍不退）：

```bash
# 若用 setsid/进程组启动，直接杀整个进程组（GUI 插件即用 start_new_session + killpg）
# PID=<has run 根进程 PID>；kill -- -<PGID>
```

便捷封装：`scripts/dev_sim.sh start|stop|status`（`start` 负责 §4 的后台化与日志落盘、`stop` 封装上面的优雅停止 + 超时兜底、`status` 查存活）。它属于本工作流的配套脚本，与延迟工具类一并落地。

## 7. 完整清单（实现→构建→运行→验证→清理）

```bash
# 1) 实现：改动 src/has/ 代码与 src/has/has_core/config/*.yaml
#    （config/*.yaml 为 symlink-install，改后无需 rebuild，重启节点即生效）

# 2) 构建
source scripts/setup.sh
has build has_core            # 只编 has_core；改动仅 yaml 时可跳过

# 3) 准备临时配置 + 启动（前台，便于脚本接管）
mkdir -p "${HAS_WS_PATH}/.sim_log/verify"
#   ...写 launch.yaml（§2 模板，按需改 delay 相关话题）...
HAS_CONFIG_DIR="${HAS_WS_PATH}/.sim_log/verify" \
  has run --gui false 2>&1 | tee "${HAS_LOG_DIR}/terminal_logs/verify_run.log"

# 4) 等就绪 + 验证（另开终端）
ros2 topic hz /sim/odom --once >/dev/null   # 就绪探测
python3 scripts/verify_topic_delay.py ...   # §5

# 5) 清理
ign service -s /server_control -r 'stop: 1' 2>/dev/null   # 优雅停止
#   等待 has run 进程退出；超时则按 §6 兜底杀进程组
rm -rf "${HAS_WS_PATH}/.sim_log/verify"      # 可选：删临时配置
```

## 8. 常见问题

- **`terminal_log_output` 设了 true 却没有日志**：该开关仅 GUI 路径生效；无头必须外部 `tee`/重定向捕获（§4）。
- **仿真没在跑**：`gazebo_auto_run` 需为 `true`（否则要手动点播放）；或 `generated_world.sdf` 生成失败（看启动日志 ERROR，检查 `track.name` 是否存在）。
- **`final_waypoints` 无输出 / 车辆不走**：赛道缺少 `path` 中线（用 track-editor 编写），属合法空转状态。
- **暂停时**：sim 时间不推进，odom/点云时间戳重复是预期行为；延迟类验证应在开跑状态下进行。
- **关闭后仍有进程残留**：确认启动时用了 `setsid`/独立进程组，再用 `kill -- -PGID` 兜底；检查 `pgrep -af 'gz sim|ign gazebo'`。
- **`$DISPLAY` 存在但指向不可用的 X server（如失效的 X 转发）时 gz server 崩溃**：表现是启动日志末尾 `X Error of failed request: BadValue` 后 `process has died`。此时 `-s` 无头也要初始化渲染引擎，而 `launch_gazebo.launch.py` 只在**没有** `$DISPLAY` 时才附加 `--headless-rendering`（EGL）；`$DISPLAY` 非空但连不上 X（CI/容器/SSH 会话常见）会误走 X 路径。无头验证统一 `unset DISPLAY`（或 `DISPLAY=` 置空）再启动即可。
- **`$HOME` 不可写时 gz 日志缺失**：`~/.ignition/gazebo/log` 创建失败只会告警（`Failed to create log directories`），仿真照常运行，不影响验证结论；需要 gz 自己的日志时把 `HOME` 指向可写目录（如 `.sim_log/ign_home`）。
- **`~/.ros/log` 写失败导致 launch 启动即崩**（沙箱/只读 HOME/CI 环境）：导出 `ROS_LOG_DIR` 指向可写目录（如 `${HAS_WS_PATH}/.sim_log/ros_log`）再启动，否则 `rclcpp::init` 抛 `OSError: Read-only file system`。
- **双版本命令族差异**：Humble 用 `ign` 命令 + `ignition.msgs.*` 类型；Jazzy 必须用 `gz` 命令 + `gz.msgs.*` 类型（`ign` 命令在 Jazzy 不存在）。环境变量同理：`IGN_GAZEBO_*` 只在 Humble，Jazzy 是 `GZ_SIM_*`。判断当前版本：`source /opt/ros/${ROS_DISTRO}/setup.bash` 后 `command -v gz`。
- **无头渲染的 EGL 告警可忽略**：SSH/CI 无显卡环境下 `gz sim -s --headless-rendering` 会打印 `libEGL warning: ... failed to create dri2 screen` 等，属渲染引擎降级提示，不影响仿真推进（RTF 正常即可判定运行良好）。
