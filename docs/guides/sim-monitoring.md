# 仿真性能监测指南

观测仿真运行在 Gazebo 引擎上的性能表现（实时率、步进、时钟），定位 CPU 物理与 GPU 渲染瓶颈。适用于 Gazebo Fortress（ign-gazebo6）。

## 1. 已实现接口：`/sim/world_stats`

由 `ros_gz_bridge.yaml` 将 Gazebo 服务器发布的 `/world/default_world/stats`（`gz.msgs.WorldStatistics`）桥接为 ROS 2 话题 `/sim/world_stats`（`ros_gz_interfaces/msg/WorldStatistics`）。

一条消息内同时携带以下字段，无需再新增桥接条目：

| 字段 | 含义 | 用途 |
|---|---|---|
| `real_time_factor` | 实时率（仿真时间/墙钟时间） | 综合性能指标；低于 1 说明引擎算不过来 |
| `iterations` | 已执行仿真迭代步数 | 配合墙钟得"每秒步数"，反映引擎循环节奏 |
| `sim_time` | 仿真时间 | 与墙钟比较可看累积漂移 |
| `real_time` | 真实墙钟时间 | 同上 |
| `pause_time` | 暂停累计时间 | 暂停状态追踪 |
| `publishing_time` | 发布本条统计耗时 | 统计本身的开销 |

### 消费命令

```bash
# 只看实时率（采样一条）
ros2 topic echo /sim/world_stats --field real_time_factor --once

# 连续观察
ros2 topic echo /sim/world_stats --field real_time_factor

# 观察发布节奏（SceneBroadcaster 周期性发布）
ros2 topic hz /sim/world_stats
```

## 2. 预留接口与计划

以下指标本期仅文档化，尚未实现。设计上均为"追加桥接条目或外部工具"，无需改插件代码。

### 2.1 仿真时钟桥（计划中）
- **接口**：`/world/default_world/clock`（`gz.msgs.Clock`）→ ROS `/clock`（`rosgraph_msgs/msg/Clock`）
- **用途**：rosbag 时间同步、下游节点时间戳一致性校验（`current_pose` 等曾出现非递增时间戳告警，可借此定位）
- **实现**：`ros_gz_bridge.yaml` 追加一条 `GZ_TO_ROS` 桥接即可

### 2.2 传感器节拍核对清单（无代码）
配置频率的达成情况直接决定"仿真是否喂饱了算法栈"：

```bash
ros2 topic hz /sim/odom          # 期望 500 Hz
ros2 topic hz /sim/lidar/points  # 期望 10 Hz
ros2 topic hz /sim/tf            # 场景广播节奏
```

### 2.3 瓶颈定位流程（无代码）
RTF 是综合指标，分解它需区分 CPU 侧（物理/系统循环）与 GPU 侧（渲染/lidar/相机）：

```bash
# 运行中采样：
nvidia-smi --query-gpu=utilization.gpu,memory.used --format=csv -l 2   # GPU 占用
top -b -n 1 | grep -i ign                                           # ign gazebo CPU 占用
```

- GPU 占用高 → 成本在渲染/传感器（gpu_lidar、未来的相机），考虑降采样或降 `update_rate`。
- `ign gazebo` 进程 CPU 高且 RTF < 1 → 成本在物理/系统循环，优先检查 `base.sdf.xacro` 的 `max_step_size` 与碰撞体数量。

## 3. 基准测量套路（headless）

改参数前后做 A/B 对比，结论才可靠：

```bash
# 1. 环境（同 collision-debug 指南）
source /opt/ros/humble/setup.bash && source install/setup.bash
export HPS_WS_PATH="$PWD" HPS_CONFIG_DIR="$PWD/.config"
xacro install/hps_description/share/hps_description/worlds/base.sdf.xacro \
  track_config:=$PWD/install/hps_description/share/hps_description/tracks/default/fsd_racetrack_1.track.json \
  > .sim_log/generated_world.sdf

# 2. 起 server（-s 无 GUI，-r 自动开始）
ign gazebo -s -r .sim_log/generated_world.sdf &

# 3. 采样 RTF（连续 N 秒取均值，或用 --once 采多点）
ign topic -e -t /world/default_world/stats -n 100 | grep real_time_factor
```

注意事项：

- `real_time_factor` 采样期间若 `iterations` 停滞，说明仿真被暂停，数据无效。
- 只改一处参数、每次只动一个变量，避免混淆来源。
