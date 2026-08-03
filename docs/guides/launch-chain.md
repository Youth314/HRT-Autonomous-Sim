# 启动链路指南

HPS 仿真系统的启动入口、配置流向与优雅关闭方式。适用于"我想启动/停止/扩展一次仿真"的所有场景。

## 1. 启动入口

所有工作流统一走 `hps` 命令（先 `source scripts/setup.sh`）：

```bash
hps run                 # 等价于 hps run --gui true
hps run --gui false     # 跳过启动配置 GUI，直接读取 .config/launch.yaml 启动
```

`hps run` 透传给 `ros2 launch hps_bringup launch_hps.launch.py use_gui:=<true|false>`。`use_gui` 的默认值来自 `hps_bringup/config/launch.yaml`（安装包内，`launch_hps.launch.py` 读取）。

## 2. 两条启动路径

```
hps run  ──►  ros2 launch hps_bringup launch_hps.launch.py use_gui:=true|false
              ├─ 环境检查(HPS_WS_PATH / HPS_CONFIG_DIR / HPS_LOG_DIR) → 缺失则整树退出
              │
              ├─ use_gui=true   ──► rqt --standalone hps_rqt_launch（HPS Launcher 插件）
              │                        │ ① 配置页: start.yaml 默认值 → GUI → 保存到 HPS_CONFIG_DIR/launch.yaml
              │                        │ ② StartSim 按钮 → 启动 ros2 launch hps_core hps_core.launch.py（子进程）
              │                        │ ③ StopSim 按钮 / 关闭插件 → 向子进程组发 SIGINT 优雅关闭
              │                        └ 控制面板(内嵌): Go/Reset、速度/角速度滑条、车辆状态
              │
              └─ use_gui=false ──► IncludeLaunchDescription hps_core.launch.py（直接启动）
```

**关键点**：

- GUI 模式下，`hps_core.launch.py` 由 Launcher 插件作为**子进程**启动，Launcher 保留句柄并轮询状态；插件关闭时会顺带停止仿真，避免孤儿进程。
- 两条路径的下半段相同：最终都执行 `hps_core.launch.py`。

## 3. hps_core.launch.py 内部结构

```bash
读 HPS_CONFIG_DIR/launch.yaml（失败 → 整树退出）
 ├─ 配置开关节点（launch.yaml 的 ros_topics.<topic>.enabled 控制）:
 │    sense_cone_bbox_pub/marker · ins_output_pub · current_pose_pub
 │    global_map_marker · lidar_output_pub/marker · ecu_msg_pub
 │    foxglove_bridge · final_waypoints_sub（顶层 final_waypoints_sub_node 开关）
 ├─ 常开节点: racecar_state_node · command_sub_node · final_waypoints_pub_node
 ├─ gazebo:  launch/launch_gazebo.launch.py
 │     读 launch.yaml 的 gazebo_log / gazebo_auto_run / gazebo_headless 与 track.name
 │     → xacro 生成 world SDF（临时写 HPS_LOG_DIR/generated_world.sdf）→ ros_gz_sim gz_sim（on_exit_shutdown:=true）
 ├─ bridge:  launch/launch_bridge.launch.py
 │     tf_pub_node + ros_gz_bridge parameter_bridge（config/ros_gz_bridge.yaml）
 └─ load_racecar: hps_description launch/load_racecar.launch.py
       xacro racecar.sdf → ros2 run ros_gz_sim create（位姿来自 launch.yaml 的 track.start_pose）
```

## 4. 配置流向

严格分两类（见 CLAUDE.md）：

| 类别 | 位置 | 谁读 | 是否可运行时改 |
|---|---|---|---|
| 用户配置（启动配置） | `${HPS_CONFIG_DIR}/launch.yaml` | launch 文件、rqt Launcher、`LaunchConfig`、`TrackProvider` | 启动前可改 |
| 系统配置 | 包内 `config/*.yaml`（如 `hps_core/config/tf.yaml`） | 各节点经 package-share 读取 | 只读 |

GUI 模式的配置链：

```
hps_rqt_launch/config/start.yaml（默认值）
   │  rqt 插件加载到控件（QSettings 缓存，支持迁移旧值）
   ▼
用户改控件 → current_config
   │  StartSim 时 save_config_to_yaml
   ▼
HPS_CONFIG_DIR/launch.yaml  ──►  hps_core.launch.py / launch_gazebo / load_racecar / 各节点
```

## 5. 优雅关闭（三种方式）

HPS 节点统一继承 `hps::common::ManagedNode`（见 [生命周期设计](../design/managed-node-lifecycle.md)）：
SIGINT/SIGTERM 与 `~/shutdown` 服务最终都收敛到 `Stop()`（相位 kRunning → kStopping → OnStop() → kStopped），
因此以下任意一种关闭都是**优雅关闭**（定时器停止、资源清理后进程才退出）。

```bash
# ① 终端 Ctrl+C（hps run --gui false 直跑，或 launch 树的直接子进程）
Ctrl+C        # 发送 SIGINT 到前台进程组 → 各节点走 Stop()

# ② Launcher GUI 的「停止仿真」按钮 / 关闭插件
#    插件向子进程组发送 SIGINT → ros2 launch 优雅关闭并终止所有子进程

# ③ 单节点 / 脚本化关闭（不动其他节点）
ros2 service call /<node_name>/shutdown std_srvs/srv/Trigger "{}"
# 例：ros2 service call /racecar_state_node/shutdown std_srvs/srv/Trigger "{}"
```

关闭后预期日志：每个受管节点依次打印 `Node is shutting down.` → `Node stopped.`，
gz 靠 `on_exit_shutdown:=true` 随 launch 树退出。

## 6. 如何新增一个节点

1. 继承 `hps::common::ManagedNode`（`src/hps/hps_core/include/hps_core/common/ManagedNode.hpp`），在构造函数里创建发布/订阅；
   需要清理逻辑时覆写 `OnStop()`。
2. Main 文件缩成一行：`return hps::common::RunNode<hps::XxxNode>(argc, argv);`
   （见 `src/hps/hps_core/app/CommandSubNodeMain.cpp`）。
3. `hps_core/CMakeLists.txt` 新增 executable，`ament_target_dependencies` 至少包含
   `rclcpp`、`std_srvs`（ManagedNode 用 `std_srvs/srv/Trigger`）。
4. 想加 GUI 开关：在 `hps_rqt_launch/hps_rqt_launch/config_specs.py` 的 `TOPIC_SPECS` / `WIDGET_SPECS`
   注册一行，`.ui` 中拖入对应控件后 `tools/ui2py.py` 转成 Python。
5. 在 `hps_core/launch/hps_core.launch.py` 的 `build_config_dependent_actions` 中按配置开关启动。

## 7. 常见问题

- **GUI 模式下 Ctrl+C 停不掉仿真**：Launcher 以新会话（独立进程组）启动 `hps_core`，终端 Ctrl+C 不会传到子进程；请用「停止仿真」按钮或关闭 Launcher。
- **`hps run --gui false` 没有控制面板**：运行控制面板已并入 Launcher（GUI 模式）。
  无 GUI 模式如需操控，手动开面板：`ros2 run rqt --standalone hps_rqt_control.hps_rqt_control_plugin.HpsRqtControlPlugin`，
  或用 `hps_testing` 的键盘/回放工具。
- **想保留日志**：GUI 勾选"日志输出"，写入 `$HPS_LOG_DIR/terminal_logs/`。
