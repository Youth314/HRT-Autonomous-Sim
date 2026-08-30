# 新老仿真功能对比与迁移取舍

> 老仿真：`/home/youth/HRT/Simulation/Simulation_ws`（自称 `ignition_sim`，EUFS Sim 2.0 的 Gazebo Fortress 移植 + HRT 深度魔改版）
> 新仿真：本工作空间 `__HAS_WS_KEEP__`（HRT Autonomous Sim，全自研）
>
> 本文档记录两代仿真的功能对比结论，作为"以新仿真为基础开发、对老仿真取其精华去其糟粕"的迁移依据。
> 调研日期：2026-07-26。老仿真路径以 `Simulation_ws/src/` 为根简写。

---

## 1. 总体定位对比

| 维度 | 老仿真 Simulation_ws | 新仿真 __HAS_WS_KEEP__ |
|---|---|---|
| 血统 | EUFS Sim 2.0 → Fortress 移植 + 补丁式魔改 | HRT 全自研，原生 Fortress + ros_gz |
| 车辆运动 | "幽灵车"：link 全部 `kinematic` + `collide_bitmask 0`，解析自行车模型积分后直接写 Pose（`eufs_racecar/sdf/eufs_base.sdf.xacro`、`eufs_plugins/gazebo_race_car_model/src/gazebo_ros_race_car_model.cpp`） | 车辆 `static`，自研四段可插拔动力学链 Executor→Tire→Force→Integrator（`src/has/has_gazebo/include/has_gazebo/racecar/control/`），另留 `GazeboPhysicsIntegrator` 走 DART 的备选后端 |
| 动力学模型 | DynamicBicycle（Pacejka + 低速运动学混合，`eufs_models/src/dynamic_bicycle.cpp`）/ PointMass | Pacejka 四轮独立 + 载荷转移 + 摩擦圆（`tires/models/DefaultTireModel.hpp`），策略注册表工厂（`src/racecar/control/RacecarModelFactory.cpp`），另有神经动力学实验线 |
| 车辆描述 | URDF/SDF 双轨方案（同一配置跑两次 xacro，`eufs_racecar/launch/load_car.launch.py`） | 纯 SDF + xacro，参数收敛到唯一 `src/has/has_description/config/racecar.yaml` |
| 赛道信源 | png/csv/launch/world 四格式互转（`eufs_tracks/src/eufs_tracks/ConversionTools.py`，2011 行） | `*.track.json` 唯一信源（schema：`src/has/has_core/schemas/track.schema.json`），运行期 xacro 直接加载（JSON 是 YAML 合法子集）生成 world，C++ 侧经 `TrackProvider` 读取 |
| 感知模拟 | `gazebo_cone_ground_truth`（FOV 裁剪 + 颜色缺失 + 距离指数噪声）+ `simulate_perception`（全局累积建图 → `/lidar_output`） | `/lidar_output`（增量建图 + 三类 TTL 噪声，`src/has/has_core/src/topics/lidar_output_pub/`）+ `/sense_cone_bbox`（单帧检测） |
| 碰撞检测 | 实质不存在（ghost 车 `collide_bitmask 0`，撞锥桶无反馈） | contact sensor + static 锥桶方案（DART 计算接触；早期"bullet 可算 static-static 接触"系 DART 时代误标，2026-08 实证 bullet contact 特征缺失，见 [cone-collision-detection.md](cone-collision-detection.md)） |
| 状态机 | FSAC 语义 AS/AMI 状态机（`eufs_plugins/gazebo_race_car_model/src/state_machine.cpp`） | 通用车辆生命周期状态机（`src/has/has_core/include/has_core/racecar/RacecarStateMachine.hpp`），无 mission 概念 |
| 配置管理 | GUI 滑条 → 重写 csv/launch 的脆弱流程 | 用户配置（`${HAS_CONFIG_DIR}/launch.yaml`）与系统配置（包内 YAML）硬性分层 |
| 文档 | 中文 README 详尽但多处与代码脱节 | guides/design ADR 分类，感知节点带 ARCHITECTURE.md |

**核心判断**：新仿真在架构上全面胜出（动力学链、配置管理、噪声框架、文档、碰撞检测都更好），不存在"老仿真整体更强的子系统"。但老仿真在**功能完整度**上有一批新仿真尚未覆盖的东西，即下文的"精华"。

---

## 2. 精华：建议从老仿真吸收的功能（按价值排序）

### 2.1 随机赛道生成器 ⭐ 最高价值缺口

- **老仿真实现**：`eufs_tracks/src/eufs_tracks/TrackGenerator.py`（2156 行，完整可用）
  - micro 组件拼接：`STRAIGHT` / `CONSTANT_TURN` / `HAIRPIN_TURN`，带权重随机抽取（`generic_micro` / `refocus_micro` / `connector_micro` 等装饰器体系）
  - 几何合法性校验：`has_self_intersection()`（自交检测）、`min_turn_radius_ok(min_R=6.0)`（最小转弯半径）、`no_acute_angles(min_angle_deg=60)`（锐角检测）、`resample_equal_arc()`（等弧长重采样）、`chaikin_closed()`（Chaikin 平滑）
  - 预设：150m / 250m（`get_presets()`）
  - GUI：`eufs_tracks/src/eufs_tracks/TrackGeneratorModule.py` + `resource/track_generator.ui`
- **新仿真现状**：`src/tools/track/track_generator/track_generator.py` 是**空 stub**；`others/random-track-generator/`（FS Team Delft，Voronoi + 三次样条）仅作参考、未集成
- **迁移建议**：移植其**几何生成与校验算法**，输出端改写为 `*.track.json`（新仿真唯一信源格式）。**不要**照搬它的 png/csv/world 四格式流水线和 rqt GUI——可以做成 CLI 或集成进 `tools/track-editor/`

### 2.2 AS/AMI 比赛状态机语义

- **老仿真实现**：`eufs_plugins/gazebo_race_car_model/src/state_machine.cpp` + `include/.../state_machine.hpp`
  - AS 状态：`AS_OFF → AS_READY →(等 5.0 s)→ AS_DRIVING →(mission_completed)→ AS_FINISHED`，另有 `AS_EMERGENCY_BRAKE`
  - AMI 任务枚举（`eufs_msgs/CanState`）：ACCELERATION / SKIDPAD / AUTOCROSS / TRACK_DRIVE / JOYSTICK / MANUAL 等
  - **门禁逻辑**：`canDrive()` 为假时 `onCmd()` 强制急停指令（`steering=0, acceleration=-100, speed=0`）
  - 接口：`/ros_can/state`(CanState)、`/ros_can/mission_completed`(Bool)、服务 `/ros_can/reset`、`/ros_can/ebs`、`/ros_can/set_mission`
- **新仿真现状**：`RacecarStateMachine`（UNLOADED→INITIALIZING→READY→DRIVING→COMPLETED/EBS）是通用生命周期，**无 mission 维度；COMPLETE 事件无自动触发源**（状态机预留了，但没有圈数/终点检测节点）
- **迁移建议**：在事件/状态双通道设计（见 [cone-collision-detection.md](cone-collision-detection.md) 的架构约定）之上补充：① mission 维度；② DRIVING 前的 canDrive 门禁；③ 完赛检测节点作为 COMPLETE 事件源。注意老仿真也**没有**圈速计时（`eufs_msgs/LapStats.msg` 定义了完整字段但无人发布），这是两代共同缺口，需自研

### 2.3 相机仿真 + 实车传感器标定参数

- **老仿真实现**：`eufs_sensors/`——单一 `config/fortress_sensors.yaml` 驱动 `sdf/` 与 `urdf/` 两套 xacro
  - **海康双目相机**（hik_left/right，`eufs_sensors/sdf/camera.sdf.xacro`）：真实标定内参，高斯噪声 stddev 0.007，输出 `/cam_left`、`/cam_right` + `/camera_info`
  - 禾赛 AT128 激光雷达（`sdf/lidar.sdf.xacro`）：真实参数（注意其 xacro 里噪声 stddev 硬编码 0.01 覆盖了 yaml 的 0.001——迁移时别继承这个 bug）
- **新仿真现状**：**无相机**（README-DEV 开发计划中的 TODO）；激光雷达为通用参数（640×64 线，`src/has/has_description/config/racecar.yaml` 的 sensors 段）
- **迁移建议**：双目相机的 SDF 定义与标定内参可直接搬进 `racecar.sdf.xacro` + `racecar.yaml`，桥接规则补进 `src/has/has_core/config/ros_gz_bridge.yaml`

### 2.4 感知噪声的"距离指数模型"

- **老仿真实现**：`eufs_plugins/gazebo_cone_ground_truth/src/gazebo_cone_ground_truth.cpp`（750 行）的 `addNoiseToConeArray()`
  - 相机深度噪声随距离指数增长：`camera_x_noise = a·exp(b·dist)`，a=0.0184，b=0.2106；横向噪声 = 纵向/5
  - 与激光雷达常数噪声按 `camera_noise_percentage` 加权融合，写入消息 `covariance`
  - FOV 裁剪思路也值得参考：lidar 可见 ∩ 相机不可见 → 归入无色锥桶（`unknown_color_cones`），模拟真实感知的颜色缺失（`fovCones()`）
  - ⚠️ 注意老仿真当前 `eufs_plugins/sdf/eufs_plugins.sdf.xacro` 里这些噪声参数全配 0，即实际被关掉了——参数值要用代码里的默认/注释值
- **新仿真现状**：`/lidar_output` 的位置噪声是固定高斯 σ=0.1（`src/has/has_core/config/lidar_output_pub.yaml`）；`/sense_cone_bbox` 的噪声接口**预留未实现**（`src/has/has_core/src/topics/sense_cone_bbox_pub/`）
- **迁移建议**：在新仿真已有的 TTL 噪声框架里增加"距离相关"噪声模式，参数从老仿真抄；正好可以用它填 `sense_cone_bbox` 的噪声空缺

### 2.5 转向零偏（Steer Offset）——HRT 实战经验产物

- **老仿真实现**：launcher GUI 滑条 -30~30 → **-3.0°~+3.0°** 转向机械零点偏移（`eufs_launcher/src/eufs_launcher/LauncherModule.py` 的 `get_steer_offset_deg()`），一路作为 ROS 参数注入 `eufs_control/src/command_publisher.cpp`
- **用途**：赛场跑完直线后回放数据包，在仿真里标定转向零偏，省实车试错
- **新仿真现状**：无
- **迁移建议**：实现成本极低——`racecar.yaml` 执行器段加一个偏置参数（`executors/models/BicycleExecutorModel` 应用），`has_rqt_launch` 加一个滑条/SpinBox

### 2.6 初始位姿噪声 + 锥桶位置噪声

- **老仿真实现**（`LauncherModule.py`）：
  - Noisiness 滑条：发车位姿随机偏移，最大 **0.5 m** 位置 + **20°** 航向，方向随机（`INIT_POSE_XY_SIGMA_MAX_M` / `INIT_POSE_YAW_SIGMA_MAX_RAD`，采样在 `eufs_launcher/launch/simulation.launch.py`）
  - Cone Noise 滑条：0~**0.4 m** 锥桶位置随机偏移（`MAX_CONE_NOISE`，写进 csv）
- **新仿真现状**：有 `random_teleport_node`（运行时随机传送）但无"带噪发车"和"赛道级扰动"
- **迁移建议**：新仿真赛道是 JSON 信源 + 构建期生成，实现比老仿真改 csv 干净得多——可在 xacro 组装或 MapLoader 层加扰动参数（注意保持可复现：记录 seed）

### 2.7 老仿真的赛道资产

- **老仿真赛道**（`eufs_tracks/`，14 条）：`acceleration`、`skidpad`、`small_track`、`big_track`、`comp_2021`、**`RACEMAP_24D`**（HRT 24 赛季实车赛道）等
- **导出工具**：`eufs_tracks/src/eufs_tracks/track_gen.py`（849 行）——SDF 反解 CSV、**`generate_midpoints()` 生成赛道中线**、`plot_track()` 绘图、样条平滑
- **新仿真现状**：13 条赛道（`src/has/has_description/tracks/default/`），主要是 fsd_racetrack 系列 + acceleration + figure8；**缺标准 skidpad**（需确认 figure8 是否等价）、缺 RACEMAP_24D
- **迁移建议**：用 `track_gen.py` 把 RACEMAP_24D、skidpad、comp_2021 导出坐标，转成 `*.track.json`。`generate_midpoints()` 的中线逻辑对新仿真 track schema 的可选 `mid_points[]` 字段正好有用

### 2.8 一键拉起算法栈联调（取思路，去实现）

- **老仿真实现**：MissionControlGUI（`eufs_rqt/src/eufs_rqt/MissionControlGUI.py`）选任务后 `spawn_in_terminal()` 起 gnome-terminal → tmux 四分屏拉起 `hrt_sense` / `lidar_slam` / `pathplanninga` / `control` 全栈（脚本：`eufs_launcher/scripts/{acceleration,skidpad,tracka,trackb}`）
- **糟粕部分**：gnome-terminal 硬依赖、tmux 会话名硬编码、**`/home/hrt/hrt_25/install/...` 绝对路径硬编码**（rviz 配置，换机器即失效）
- **迁移建议**：能力值得要，实现全部重做——用 ROS 2 launch 文件 + 环境变量定位算法栈工作空间，接进 `has_rqt_control` 或 launch.yaml 开关

### 2.9 干湿地参数预设

- **老仿真实现**：`eufs_racecar/robots/eufs/configDry.yaml` / `configWet.yaml`，只差 Pacejka B/C/D 三个系数（干：12.56/-1.38/1.60；湿：15.07/-1.66/1.31），GUI 下拉切换
- **迁移建议**：新仿真 `racecar.yaml` 是唯一参数源，加一个轮胎参数 preset 段 + GUI 选项即可，成本极低

### 2.10 其他小项

- **ECU_Msgs 周期发送**：老仿真 MissionControlGUI 的 ECU_Msgs 复选框以 50 Hz 持续发 `can_msgs/EcuMsg` 模拟 RES；新仿真 `EcuMsgPubNode`（`src/has/has_core/src/racecar/EcuMsgPubNode.cpp`）只在 START 时发一次。如算法侧依赖持续心跳，需对齐行为
- **INS 字段对照文档**：老仿真 `eufs_plugins/ins_plugin/INSOutput_field_mapping.md` 明确记录了 `INSOutput` 哪些字段是真值/硬编码/留空。新仿真 `INSOutputPubNode`（`src/has/has_core/src/topics/INSOutputPubNode.cpp`）走同类合成路线（同样的 35°N/122°E 基准），各字段的坐标系/单位/符号按硬件 Asensing CAN 协议约定，见 [ins-output-data-interface.md](ins-output-data-interface.md)——迁移算法时应对照该文档核对字段语义一致性，避免算法在两代仿真间行为不一致
- **实时车速显示**：老仿真 MissionControlGUI 有 SpeedDisplay（订阅 `/ground_truth/state`）；新仿真 `has_rqt_control` 可加一个订阅 `/sim/odom` 的等价显示

---

## 3. 糟粕：不建议带过来的

| 项 | 位置 | 不要的理由 |
|---|---|---|
| URDF/SDF 双轨方案 | `eufs_racecar/launch/load_car.launch.py`、`eufs_sensors/{sdf,urdf}/` | 为兼容 RViz2 被迫做的双份维护；新仿真走 Foxglove + MarkerArray 已绕开该需求 |
| 四格式赛道互转体系 | `eufs_tracks/src/eufs_tracks/ConversionTools.py`（2011 行） | JSON 唯一信源 + Web 编辑器（`tools/track-editor/`）完全取代；只在一次性迁移旧赛道时当工具用 |
| 协议层字段复用黑话 | `eufs_control/src/ground_truth_republisher.cpp` | `position.z` 装航向角、`orientation.z` 装角速度、`orientation.w` 装速度、坐标系旋 90°——非标准 hack；需要兼容旧接口时应显式定义消息 |
| launch→csv→加噪→csv→launch 启动重写流程 | `LauncherModule.py::launch_button_pressed()` | 脆弱且不可复现；新仿真"写 launch.yaml + 保存 generated_world.sdf"是更好的答案 |
| gnome-terminal/tmux/绝对路径拉起算法栈 | `eufs_launcher/scripts/{acceleration,skidpad,tracka,trackb}` | `/home/hrt/hrt_25/...` 硬编码，换机器失效；见 2.8 重做方案 |
| 10 秒硬等 spawn | `load_car.launch.py` 的 `TimerAction(period=10.0)` | 脆弱的时序假设 |
| four_steering 四轮转向 | `eufs_models/src/four_steering.cpp`（0 字节）+ `include/eufs_models/four_steering.hpp` | 未完成；include guard 还写错成 `#ifdef`（永不编译）。如需四轮转向，在新仿真执行器策略链里新写 |
| 其他技术债 | — | `resetConePosition()` Fortress 下空壳；INS 插件不读 SDF `<topic>` 参数、线加速度固定 `[0,0,9.81]`；`getWheelSpeeds` 前轮转速硬编码 999；Color Noise 滑条是死代码；lidar 噪声 xacro 硬编码覆盖 yaml；多处 README 与代码脱节（如 cone plugin README 写 `/fusion/cones` 实为 `/perception/cones`） |

---

## 4. 两代共同缺口（老仿真也帮不上，需自研）

- **圈速计时 / 性能统计**：两边都只有消息定义（老仿真 `eufs_msgs/LapStats.msg`），无运行时实现
- **完赛自动判定**：新仿真 COMPLETE 事件无触发源；老仿真靠算法侧发 `/ros_can/mission_completed`
- **批量实验编排**：新仿真有原料（`--gui false` 无人值守 + `command_replay_node` 回放 + debug snapshot CSV），但无编排脚本
- **IMU 桥接**：新仿真物理 IMU 已删除（2026-08，幽灵车下无意义且零消费者，见 [coordinate-system.md](coordinate-system.md)）；将来算法若需 IMU，走 has_core 合成路线（仿 INSOutput 从 odom 派生）

---

## 5. 附：老仿真接口速查（迁移算法时对照用)

老仿真的算法接口（供确认新仿真话题覆盖度）：

| 老仿真话题 | 类型 | 新仿真对应 |
|---|---|---|
| `/command`（订阅） | `autoware_msgs/Command` | `/command` ✅ 一致 |
| `/cmd` | `ackermann_msgs/AckermannDriveStamped` | 无（新仿真控制链走 `/algo/cmd` Twist） |
| `/ground_truth/state` | `eufs_msgs/CarState` | `/sim/odom`（Odometry） |
| `/current_pose` + `/imu_vel` | PoseStamped（字段复用 hack）/ TwistStamped | `/current_pose`（`CurrentPosePubNode`，需核对字段语义是否延续了 hack） |
| `/lidar_output` | `lidar_msgs/LidarOutput` | `/lidar_output` ✅ 同型 |
| `/INSOutput` | `ins_msgs/INSOutput` | `/INSOutput` ✅ 同型 |
| `/perception/cones` | `eufs_msgs/ConeArrayWithCovariance` | `/sense_cone_bbox`（BoundingBoxArray，类型不同） |
| `/pandar_points` | PointCloud2 | `/sim/lidar/points` |
| `/cam_left`、`/cam_right` | Image | 无（相机未实现，见 2.3） |
| `/ros_can/state` | `eufs_msgs/CanState` | `/core/racecar_state`（String，语义不同，见 2.2） |
| `/ECU_msg` | `can_msgs/EcuMsg` | `/ECU_msg` ✅ 同型（发送时机不同，见 2.10） |
