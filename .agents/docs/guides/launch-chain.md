# 启动链路指南

HAS 仿真系统的启动入口、配置流向与优雅关闭方式。适用于"我想启动/停止/扩展一次仿真"的所有场景。

## 1. 启动入口

所有工作流统一走 `has` 命令（先 `source scripts/setup.sh`）：

```bash
has run                 # 等价于 has run --gui true
has run --gui false     # 跳过启动配置 GUI，直接读取 .config/launch.yaml 启动
```

`has run` 透传给 `ros2 launch has_bringup launch_has.launch.py use_gui:=<true|false>`。`use_gui` 的默认值来自 `has_bringup/config/launch.yaml`（安装包内，`launch_has.launch.py` 读取）。

## 2. 两条启动路径

```
has run  ──►  ros2 launch has_bringup launch_has.launch.py use_gui:=true|false
              ├─ 环境检查(HAS_WS_PATH / HAS_CONFIG_DIR / HAS_LOG_DIR) → 缺失则整树退出
              │
              ├─ use_gui=true   ──► 随机发车位姿节点（randomize_start_pose_node，会话级常驻）
              │                        │      │（GUI 按钮「随机初始化位姿」每点一次调一次 /randomize_start_pose）
              │                        ▼
              │                     rqt --standalone has_rqt_launch（HAS Launcher 插件）
              │                        │ ① 配置页: start.yaml 默认值 → GUI → 保存到 HAS_CONFIG_DIR/launch.yaml
              │                        │ ② StartSim 按钮 → 启动 ros2 launch has_core has_core.launch.py（子进程）
              │                        │ ③ StopSim 按钮 / 关闭插件 → 向子进程组发 SIGINT 优雅关闭
              │                        └ 控制面板(内嵌): Go/Reset、速度/角速度滑条、车辆状态
              │
              └─ use_gui=false ──► IncludeLaunchDescription has_core.launch.py（直接启动）
                                    （不自动起随机节点；agent 需随机化时自行：
                                     ros2 run has_core randomize_start_pose_node --ros-args -p randomize_on_start:=true）
```

**随机发车位姿**：随机化覆写 launch.yaml 的 `track.start_pose`，因此**必须在启动核心之前显式触发**
（GUI 按钮 / headless `--once` 命令）。launch 内没有"先写盘再放行"的屏障（Humble 局限，见
[docs/design/random-start-pose.md](../design/random-start-pose.md) §3）。

**关键点**：

- GUI 模式下，`has_core.launch.py` 由 Launcher 插件作为**子进程**启动，Launcher 保留句柄并轮询状态；插件关闭时会顺带停止仿真，避免孤儿进程。
- 两条路径的下半段相同：最终都执行 `has_core.launch.py`。

## 3. has_core.launch.py 内部结构

```bash
读 HAS_CONFIG_DIR/launch.yaml（失败 → 整树退出）
 ├─ 配置开关节点（launch.yaml 的 ros_topics.<topic>.enabled 控制）:
  │    sense_cone_bbox_pub/marker · ins_output_pub · current_pose_pub
  │    lidar_output_pub/marker · final_waypoints_pub · ecu_msg_pub
  │    ground_truth_pub · foxglove_bridge · planning_simulator（顶层 planning_simulator_node 开关）
 ├─ 常开节点: racecar_state_node · command_sub_node
 ├─ gazebo:  launch/launch_gazebo.launch.py
 │     读 launch.yaml 的 gazebo_log / gazebo_auto_run / gazebo_headless 与 track.name
 │     → xacro 生成 world SDF（临时写 HAS_LOG_DIR/generated_world.sdf）→ ros_gz_sim gz_sim（on_exit_shutdown:=true）
 ├─ bridge:  launch/launch_bridge.launch.py
 │     tf_pub_node + ros_gz_bridge parameter_bridge（config/ros_gz_bridge.yaml）
 └─ load_racecar: has_description launch/load_racecar.launch.py
       xacro racecar.sdf → ros2 run ros_gz_sim create（位姿来自 launch.yaml 的 track.start_pose）
```

## 4. 配置流向

严格分两类（见 CLAUDE.md）：

| 类别 | 位置 | 谁读 | 是否可运行时改 |
|---|---|---|---|
| 用户配置（启动配置） | `${HAS_CONFIG_DIR}/launch.yaml` | launch 文件、rqt Launcher、`LaunchConfig`、`TrackProvider` | 启动前可改 |
| 系统配置 | 包内 `config/*.yaml`（如 `has_core/config/tf.yaml`） | 各节点经 package-share 读取 | 只读 |

GUI 模式的配置链：

```
has_rqt_launch/config/start.yaml（默认值）
   │  rqt 插件加载到控件（QSettings 缓存，支持迁移旧值）
   ▼
用户改控件 → current_config
   │  StartSim 时 save_config_to_yaml
   ▼
HAS_CONFIG_DIR/launch.yaml  ──►  has_core.launch.py / launch_gazebo / load_racecar / 各节点
```

## 5. 优雅关闭（三种方式）

HAS 节点统一继承 `has::common::ManagedNode`（见 [生命周期设计](../design/managed-node-lifecycle.md)）：
SIGINT/SIGTERM 与 `~/shutdown` 服务最终都收敛到 `Stop()`（相位 kRunning → kStopping → OnStop() → kStopped），
因此以下任意一种关闭都是**优雅关闭**（定时器停止、资源清理后进程才退出）。

```bash
# ① 终端 Ctrl+C（has run --gui false 直跑，或 launch 树的直接子进程）
Ctrl+C        # 发送 SIGINT 到前台进程组 → 各节点走 Stop()

# ② Launcher GUI 的「停止仿真」按钮 / 关闭插件
#    插件向子进程组发送 SIGINT → ros2 launch 优雅关闭并终止所有子进程

# ③ 单节点 / 脚本化关闭（不动其他节点）
ros2 service call /<node_name>/shutdown std_srvs/srv/Trigger "{}"
# 例：ros2 service call /racecar_state_node/shutdown std_srvs/srv/Trigger "{}"
```

关闭后预期日志：每个受管节点依次打印 `Node is shutting down.` → `Node stopped.`，
gz 靠 `on_exit_shutdown:=true` 随 launch 树退出。

## 6. 常见问题

- **GUI 模式下 Ctrl+C 停不掉仿真**：Launcher 以新会话（独立进程组）启动 `has_core`，终端 Ctrl+C 不会传到子进程；请用「停止仿真」按钮或关闭 Launcher。
- **`has run --gui false` 没有控制面板**：运行控制面板已并入 Launcher（GUI 模式）。
  无 GUI 模式如需操控，手动开面板：`ros2 run rqt --standalone has_rqt_control.has_rqt_control_plugin.HpsRqtControlPlugin`，
  或用 `has_testing` 的键盘/回放工具。
- **想保留日志**：GUI 勾选"日志输出"，写入 `$HAS_LOG_DIR/terminal_logs/`。
