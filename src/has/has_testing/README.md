# has_testing

`has_testing` 用于承载 HAS 仿真测试与回放工具，避免把测试基础设施散落到 `has_core` 或 `has_gazebo` 中。

当前已经落地了两个基础工具：

- `command_replay_node`
  读取标准化控制命令 trace 文件，并发布与真实算法一致的 ROS 话题 `/command`
- `command_recorder_node`
  订阅真实 `/command`，并保存为与回放兼容的 trace CSV

这样我们已经具备了一个最小闭环：

```text
真实 /command
  -> command_recorder_node
  -> trace csv
  -> command_replay_node
  -> /command
```

这个包当前的定位是：

- 定义统一、轻量、可版本管理的测试输入格式
- 提供固定输入回放能力
- 为后续的 recorder、bag 转换器、状态对比工具留出统一入口

## 当前目录结构

- `has_testing/command_replay_node.py`
  控制命令回放节点
- `has_testing/command_recorder_node.py`
  控制命令录制节点
- `launch/command_replay.launch.py`
  回放 launch
- `launch/command_record.launch.py`
  录制 launch
- `command_traces/*.csv`
  标准输入 trace 示例

后续建议继续把下面这些工具继续放在这个包里：

- `ros2 bag -> trace csv` 转换工具
- 基准工况 trace 集合
- 新老仿真对比脚本

## 使用前提

### 1. 构建工作区

首次使用前，先构建工作区中至少与测试相关的包：

```bash
cd /home/youth/HRT/Simulation/__HAS_WS_KEEP__
colcon build --packages-select autoware_msgs has_testing
```

如果你已经构建过整个工作区，也可以直接跳过这一步。

### 2. 加载环境

每次打开新终端后，都需要加载 ROS 2 和工作区环境：

```bash
source /opt/ros/humble/setup.bash
source /home/youth/HRT/Simulation/__HAS_WS_KEEP__/install/setup.bash
```

如果没有 `source install/setup.bash`，通常会出现：

- 找不到 `autoware_msgs`
- 找不到 `has_testing`
- `ros2 launch has_testing ...` 无法解析包

## 最小使用流程

最小流程建议按下面顺序验证：

### 1. 启动回放节点

```bash
ros2 launch has_testing command_replay.launch.py
```

默认会加载包内示例 trace：

- `command_traces/straight_accel.csv`

### 2. 观察 `/command`

可以在另一个终端中查看回放结果：

```bash
source /opt/ros/humble/setup.bash
source /home/youth/HRT/Simulation/__HAS_WS_KEEP__/install/setup.bash
ros2 topic echo /command
```

如果回放成功，你会看到 `autoware_msgs/msg/Command` 消息按 trace 中的时间顺序被发布。

### 3. 接入整条仿真链

如果希望把固定输入直接送进当前仿真系统，可以在已经启动 HAS 仿真的情况下，再启动回放节点。链路会是：

```text
command_replay_node
  -> /command
  -> has_core::AlgoSimBridgeNode
  -> /algo/cmd
  -> ros_gz_bridge
  -> Gazebo transport
  -> RacecarCorePlugin
```

这样测试的是与真实算法一致的输入入口，而不是绕开上游链路直接向仿真内部注入命令。

## 录制真实控制命令

### 1. 启动录制节点

```bash
ros2 launch has_testing command_record.launch.py
```

默认会：

- 订阅 `/command`
- 将结果保存到当前目录下的 `./recorded_traces/`
- 自动生成一个带时间戳的文件名

### 2. 指定输出文件名

```bash
ros2 launch has_testing command_record.launch.py \
  output_name:=my_trace
```

这会生成类似：

```text
./recorded_traces/my_trace.csv
```

### 3. 指定完整输出路径

```bash
ros2 launch has_testing command_record.launch.py \
  output_file:=/absolute/path/to/my_trace.csv
```

### 4. 覆盖已有文件

```bash
ros2 launch has_testing command_record.launch.py \
  output_name:=my_trace \
  overwrite:=true
```

### 5. 录制其它话题

```bash
ros2 launch has_testing command_record.launch.py \
  subscribe_topic:=/another_command_topic
```

### 6. 录制后的使用方式

录好的文件和回放格式完全一致，所以可以直接拿来回放：

```bash
ros2 launch has_testing command_replay.launch.py \
  trace_file:=/absolute/path/to/my_trace.csv
```

## Trace 文件格式

当前使用 CSV，最小字段如下：

```csv
t,speed,steering,dv_state
0.00,0.0,0.0,0
0.50,1.0,0.0,0
1.00,2.0,2.0,0
```

字段说明：

- `t`
  相对回放起点的时间，单位秒，要求非负且非递减
- `speed`
  写入 `autoware_msgs/msg/Command.speed`
- `steering`
  写入 `autoware_msgs/msg/Command.angle`
- `dv_state`
  写入 `autoware_msgs/msg/Command.dv_state`，默认可为 `0`

格式约束：

- 第一行必须是表头
- `t` 必须从小到大排列
- `t` 可以相等，但不能倒退
- 至少需要一行数据
- 节点不会自动补点或插值，只会按文件中的采样点原样发布

重要约定：

- `steering` 的单位必须与真实算法发布 `/command.angle` 的单位保持一致
- 当前回放节点不会自行转换单位，只负责原样发布

## 当前支持的参数

`command_replay_node` 当前支持这些 ROS 参数：

- `trace_file`
  trace CSV 绝对路径；如果设置了它，会覆盖 `trace_name`
- `trace_name`
  只填写文件名，从 `has_testing/command_traces/` 中查找；可带或不带 `.csv`
- `publish_topic`
  发布话题，默认 `/command`
- `timer_period_sec`
  回放调度定时器周期，默认 `0.01`
- `start_delay_sec`
  启动后等待多久再开始回放，默认 `2.0`
- `hold_last_command`
  回放结束后是否持续保持最后一帧命令，默认 `true`
- `loop`
  回放完成后是否重新开始，默认 `false`
- `announce_each_sample`
  是否在日志里打印每一帧样本，默认 `false`

`command_recorder_node` 当前支持这些 ROS 参数：

- `subscribe_topic`
  订阅的话题，默认 `/command`
- `output_file`
  直接指定输出文件路径；如果设置了它，会覆盖 `output_dir` 和 `output_name`
- `output_dir`
  输出目录，默认 `./recorded_traces`
- `output_name`
  输出文件名，可带或不带 `.csv`；为空时自动生成时间戳文件名
- `overwrite`
  目标文件已存在时是否覆盖，默认 `false`
- `flush_every_message`
  每条消息后是否立即 flush 到磁盘，默认 `true`

## 使用方式

### 1. 启动默认示例

```bash
ros2 launch has_testing command_replay.launch.py
```

默认等价于：

```bash
ros2 launch has_testing command_replay.launch.py trace_name:=straight_accel
```

### 2. 按文件名选择默认目录中的 trace

如果目标文件位于包内 `command_traces/` 目录下，只需要传文件名：

```bash
ros2 launch has_testing command_replay.launch.py trace_name:=step_steer
```

也可以显式带上后缀：

```bash
ros2 launch has_testing command_replay.launch.py trace_name:=step_steer.csv
```

### 3. 指定绝对路径 trace 文件

```bash
ros2 launch has_testing command_replay.launch.py \
  trace_file:=/absolute/path/to/your_trace.csv
```

只要设置了 `trace_file`，节点就不会再使用 `trace_name`。

### 4. 指定启动延迟

```bash
ros2 launch has_testing command_replay.launch.py \
  trace_name:=step_steer \
  start_delay_sec:=5.0
```

适合让仿真系统、桥接节点、Gazebo 等先启动稳定，再开始送入控制命令。

### 5. 循环回放

```bash
ros2 launch has_testing command_replay.launch.py \
  trace_name:=step_steer \
  loop:=true
```

适合做重复工况测试，比如匀速圆周或蛇形输入。

### 6. 回放结束后清零

```bash
ros2 launch has_testing command_replay.launch.py \
  trace_name:=straight_accel \
  hold_last_command:=false
```

这会在回放结束时发送零值命令，而不是持续保持最后一帧。

### 7. 直接运行节点

除了 `ros2 launch`，也可以直接运行节点：

```bash
ros2 run has_testing command_replay_node --ros-args \
  -p trace_name:=step_steer \
  -p start_delay_sec:=2.0 \
  -p loop:=false \
  -p hold_last_command:=true
```

这种方式更适合单独调试节点本身。

如果要测试工作区外部的自定义文件，再改用 `trace_file`：

```bash
ros2 run has_testing command_replay_node --ros-args \
  -p trace_file:=/absolute/path/to/your_trace.csv
```

## launch 参数

`launch/command_replay.launch.py` 当前暴露了这些 launch 参数：

- `trace_file`
- `trace_name`
- `start_delay_sec`
- `loop`
- `hold_last_command`

注意：

- `publish_topic`
- `timer_period_sec`
- `announce_each_sample`

这三个参数目前没有在 launch 文件中单独暴露；如果需要，可以用 `ros2 run` 直接指定，或者后续继续扩展 launch。

`launch/command_record.launch.py` 当前暴露了这些 launch 参数：

- `subscribe_topic`
- `output_file`
- `output_dir`
- `output_name`
- `overwrite`

## 内置示例 trace

当前包内自带两个示例：

- `command_traces/straight_accel.csv`
  直线加减速工况
- `command_traces/step_steer.csv`
  定速阶跃转向工况

建议用途：

- `straight_accel.csv`
  优先检查纵向响应、速度通道和积分稳定性
- `step_steer.csv`
  优先检查转向响应、横摆动态和轨迹偏差

## 推荐测试工作流

如果我们想把这个工具真正用于“新老仿真对比”，建议按下面流程来：

### 1. 先录制真实命令

- 启动真实系统或控制算法
- 启动 `command_recorder_node`
- 录制一段 `/command`

### 2. 再验证输入链路

- 启动 `command_replay_node`
- `ros2 topic echo /command`
- 确认发布内容与 trace 一致

### 3. 再验证仿真链路

- 启动 HAS 仿真
- 启动 `command_replay_node`
- 确认 `RacecarCorePlugin` 确实收到了回放输入

### 4. 最后验证输出结果

- 记录 `current_pose`、调试状态或 CSV 日志
- 用相同 trace 跑新仿真和老仿真
- 对比轨迹、速度、yaw、yaw_rate 等关键量

这个顺序的好处是：如果结果不对，能更快判断问题是出在输入、桥接、模型，还是下游状态输出。

## 常见问题

### 1. `ModuleNotFoundError: No module named 'rclpy'`

通常是没有加载 ROS 环境：

```bash
source /opt/ros/humble/setup.bash
```

### 2. `ModuleNotFoundError: No module named 'autoware_msgs'`

通常是没有加载工作区安装环境：

```bash
source /home/youth/HRT/Simulation/__HAS_WS_KEEP__/install/setup.bash
```

如果仍然报错，先确认是否构建过 `autoware_msgs`。

### 3. `Trace file not found`

建议按这两个方向排查：

- 如果你使用的是 `trace_file`
  检查绝对路径是否正确
- 如果你使用的是 `trace_name`
  检查目标文件是否存在于 `has_testing/command_traces/`，并确认文件名拼写正确

### 4. 回放启动了，但仿真里没有响应

建议按下面顺序排查：

1. `ros2 topic echo /command`
2. 检查 `has_core` 是否已启动
3. 检查 `/command -> /algo/cmd` 的桥接链路
4. 检查车辆状态是否已经进入 `DRIVING`

### 5. 录制没有生成文件

建议按下面顺序排查：

1. 确认 `/command` 上确实有消息
2. 检查输出目录是否可写
3. 检查目标文件是否已存在且 `overwrite:=false`

## 设计目标

这个包的目标不是替代 rosbag，而是提供一个更轻量、更易编辑、更适合版本管理的测试输入格式。

建议的长期分工是：

- `ros2 bag`
  用于采集真实运行数据
- `trace csv`
  用于回放测试、基准工况和回归验证

## 后续规划

后续建议继续补齐这些工具：

- `command_recorder`
  将真实 `/command` 录制成 trace CSV
- `bag_to_command_trace`
  从 rosbag 中提取控制命令并转换成 trace
- 状态日志 recorder
  记录 `current_pose`、调试状态、模型内部变量
- 自动对比脚本
  对新老仿真在同一 trace 下的输出进行定量比较

## 键盘控制节点（从 has_core 迁移）

`has_core/include/has_core/tools/KeyboardControlNode.hpp` 的功能已迁移到本包，节点名保持为：

- `keyboard_control_node`

用于通过键盘直接发布 `/command`（`autoware_msgs/msg/Command`），适合手工联调和冒烟测试。

### 启动方式

```bash
ros2 run has_testing keyboard_control_node
```

或使用 launch：

```bash
ros2 launch has_testing keyboard_control.launch.py
```

### 按键映射

- `W`
  加速
- `S`
  刹车 / 倒车
- `A`
  向左转向
- `D`
  向右转向
- `Space`
  紧急制动
- `Q`
  退出节点

### 设备权限要求

该节点直接读取 `/dev/input/event*`（evdev），需要可访问输入设备：

```bash
sudo usermod -aG input $USER
```

执行后请重新登录终端会话再启动节点。

### 行为说明

- 默认控制周期 `20ms`（50Hz）
- 同时监听所有键盘设备（内置/外接都可）
- 忽略系统按键重复事件，仅基于真实 press/release 维护按键状态
- `W+S`、`A+D` 同时按下时按“冲突松键”处理
- 紧急制动后，按下 `W` 或 `S` 可解除
