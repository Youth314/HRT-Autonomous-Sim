# HRT Autonomous Sim (HAS)

*本文档为 HRT Autonomous Sim (HAS) 的开发文档*

## 📌 概述

具体的构建和使用说明请参考 [README.md](README.md)，本文件主要面向开发者，包含系统架构、开发规范、目录结构等内容。

## 🧱 系统架构

### 📁 目录结构

```text
HPS_ws/                  # 当前工作区目录名（HAS 改名未含目录，计划更名 HAS_ws，见「开发计划」）
├── .agents/                    # Agent 统一工作区：规范唯一真源（AGENTS.md）+ 统一文档归档（docs/）
├── src/
│   ├── has/                    # 仿真系统本体
│   │   ├── has_bringup/
│   │   ├── has_core/
│   │   ├── has_description/
│   │   ├── has_gazebo/
│   │   ├── has_msgs/
│   │   ├── has_rqt/
│   │   │   └── has_rqt_launch/
│   │   └── has_testing/
│   │
│   ├── tools/                  # 随工作空间的开发辅助脚本
│   │   └── track/
│   │       ├── validate_tracks.py
│   │       └── path_sampler.py
│   │
│   └── ...                     # 依赖包（autoware_msgs、ins_msgs、lidar_msgs、
│                               # can_msgs、jsk_recognition、hpl、pathplanninga 等）
│
├── .config/
│   ├── rqt/                     # rqt 专属配置（仅 rqt 进程注入 XDG_CONFIG_HOME）
│   └── launch.yaml
│
├── scripts/
│   ├── common.sh
│   ├── has.sh
│   ├── setup.sh
│   └── tasks/
│       ├── build.sh
│       ├── clean.sh
│       └── run.sh
│
├── tools/
│   └── track-editor/           # 独立的本地 Web 赛道编辑器
│
├── README.md                   # 使用文档
├── README-DEV.md               # 开发文档（本文件）
│
└── .sim_log/
    ├── debug_snapshots/
    ├── terminal_logs/
    └── generated_world.sdf
```

**根据以上目录结构，项目主要分为以下几个部分：**

* `.agents/`：Agent 统一工作区。所有 AI 协作代理（Claude Code、Codex 等）的协作规范唯一真源为 `.agents/AGENTS.md`（根目录 `AGENTS.md` 及各工具入口仅作指向），agent 相关文档、工具、脚本、skill 一律存放于此，不散落在仓库其他位置。

* `src/has/`：仿真系统本体的所有 ROS2 软件包，每个包负责不同的功能模块。

* `src/`（其余部分）：依赖包（消息定义、算法框架等），**手动拉取**后置于此，开发时视为只读参考。

* `.config/`：存放用户配置文件，仿真启动时会读取这些配置来控制仿真行为。

* `scripts/`：包含构建和运行等脚本，简化开发和使用流程。

* `src/tools/`：随工作空间的开发辅助脚本，如赛道格式转换与可视化工具。

* `tools/`：独立于 ROS 构建体系的开发工具，目前包含 Web 赛道编辑器 `track-editor`（详见其目录下的 README）。

* `README.md`：使用文档，包含依赖安装、构建与运行说明。

* `.sim_log/`：存放仿真日志文件，记录仿真过程中的重要事件和调试信息（调试快照、终端日志、生成的世界文件等）。

**接下来是对其中一些部分的进一步说明：**

* `src/has/`：
  * `has_bringup`：启动包，包含总 launch 文件（`launch_has.launch.py`）和启动配置文件，用于启动整个仿真系统。

  * `has_core`：核心 ROS2 包，包含与 Gazebo 无关的核心逻辑，如算法与仿真间的 ROS2 通信接口，车辆状态机等。节点类位于 `src/topics/`、`src/racecar/`，每个可执行文件对应 `app/` 下的一个 `*Main.cpp`；`config/` 中包含各节点配置及 `ros_gz_bridge.yaml` 桥接配置。
  
  * `has_description`：Gazebo 的静态资源包，包含 model、mesh、xacro、world 等资源文件，以及赛道文件目录 `tracks/`（分 `default/` 与 `user/`）。

  * `has_gazebo`：Gazebo 插件包，包含所有 Gazebo 插件（如 `RacecarCorePlugin`）及车辆动力学控制相关代码。

  * `has_msgs`：自定义 ROS 消息包，用于仿真内部通信。

  * `has_rqt`：rqt 插件包，提供可视化界面。包含 `has_rqt_launch`（启动前配置界面；运行时控制面板也集成其中），新增 GUI 的方式参见 `src/has/has_rqt/README.md`。

  * `has_testing`：测试与回放工具包（Python），提供 `command_replay_node` / `command_recorder_node` 等节点，用于录制和回放 `/command` 控制命令 trace（CSV 格式，存放于 `command_traces/`），以及键盘控制、随机传送等调试节点。

* `.config/`：目前包含 `launch.yaml` 与 `rqt/`（rqt 专属配置，仅 rqt 进程注入为 `XDG_CONFIG_HOME`），后续考虑添加通过 rqt GUI 来管理和修改多个配置文件的功能。

* `scripts/`：
  * `setup.sh`：用于设置开发环境变量，并在 shell 中注册 `has` 命令。
  * `has.sh`：统一命令分发入口，负责解析 `has build / clean / run`。
  * `common.sh`：公共 shell 函数与环境初始化逻辑。
  * `tasks/build.sh`：执行赛道 YAML 生成与 colcon build。
  * `tasks/clean.sh`：清理 build/install/log 等构建产物。
  * `tasks/run.sh`：执行仿真启动命令。

### 🛤️ 赛道文件流程

赛道的**唯一数据源**是 `src/has/has_description/tracks/` 下的 `*.track.json` 文件（格式定义见 `has_core/schemas/track.schema.json`），可以通过 `tools/track-editor` Web 编辑器进行编辑。

运行时各环节直接消费该 JSON：world 生成由 xacro 直接加载（JSON 是 YAML 的合法子集），C++ 侧统一经 `TrackProvider`（见 `has_core/include/has_core/common/README.md`）。`has build` 会先运行 `src/tools/track/validate_tracks.py` 做 schema 与语义校验，任一错误即终止构建。

## 📚 深入文档

README 之外的深度内容集中在 [.agents/docs/](.agents/docs/README.md)，分为操作指南（`guides/`，"怎么做"）与设计决策记录（`design/`，"为什么"）两类：

- [碰撞调试指南](.agents/docs/guides/collision-debug.md)：碰撞体/接触点可视化、Gazebo 命令行调试工具、headless 复现测试套路
- [启动链路指南](.agents/docs/guides/launch-chain.md)：两条启动路径、配置流向、优雅关闭三种方式
- [无头自动化仿真验证指南](.agents/docs/guides/headless-verification.md)：实现→构建→运行→验证→清理的可重复闭环（临时配置目录、日志捕获、`/server_control` 优雅关闭、验证脚本）
- [新增话题节点指南](.agents/docs/guides/add-topic-node.md)：在 has_core 新增可配置话题发布节点的端到端流程（launch + rqt + 配置 + 文档）
- [Jazzy 双机迁移开发流程](.agents/docs/guides/jazzy-migration-workflow.md)：Humble/Jazzy 双版本并行开发的机拓扑与分工、代码同步、开发循环、工作站环境清单、验证标准与风险预案
- [Jazzy 迁移现状](.agents/docs/guides/jazzy-migration-status.md)：迁移分支改动主题、双侧验证数据、遗留问题、合并门槛与衔接
- [编排层与前后端分离计划](.agents/docs/design/orchestrator-plan.md)：系统生命周期统一编排（Orchestrator 状态机 + 有序关闭 + 收敛自检）、命令/状态服务化、UI 降级为服务调用者
- [锥桶碰撞检测设计](.agents/docs/design/cone-collision-detection.md)：contact sensor 方案的约束推导与最终形态（含"锥桶为何是无重力大质量动态体"、重置信号选择等）
- [新老仿真功能对比与迁移取舍](.agents/docs/design/legacy-sim-comparison.md)：与老仿真（Simulation_ws）的逐项功能对比、迁移建议与接口对照
- [TrackProvider 设计与实施计划](.agents/docs/design/track-provider-plan.md)：赛道信息统一门面的设计模型与分期实施清单
- [随机发车位姿设计](.agents/docs/design/random-start-pose.md)：`randomize_start_pose_node` 机制——写 launch.yaml 单点落盘、蓝图 vs 有效位姿、launch 内做不了屏障的原因、GUI 按钮与 headless `--once` 两种触发
- [赛道中线流水线计划](.agents/docs/design/centerline-pipeline-plan.md)：文件只存线（path）、TrackProvider 运行时采样的中线设计与分期实施（评审中）
- [节点生命周期与受控关闭设计](.agents/docs/design/managed-node-lifecycle.md)：ManagedNode 轻量生命周期、`~/shutdown` 服务与进程组 SIGINT 的取舍；基类兼系统配置统一加载（原 NodeConfig 已并入）
- [车辆状态机补全设计](.agents/docs/design/vehicle-state-machine.md)：完赛/EBS 检测与通用制动路径、状态消息双通道（String 跨桥 + has_msgs 富消息）、GUI 配置接线与统计接口设计
- [/INSOutput 数据接口设计](.agents/docs/design/ins-output-data-interface.md)：`INSOutputPubNode` 模拟 Asensing INS570D 的消息字段契约（坐标系/单位/符号）、三方消费者换算证据、`ins_output_pub.yaml` 七段配置与已知边界（噪声/量化/时序参数来自实车 lidar_slam_bag 数据分析，工具见 `tools/bag_ins_analysis/`）

新增文档请同步更新 `.agents/docs/README.md` 索引与本节链接。


## 开发规范

### 1、ROS2 和 Gazebo 通信：

* **话题名称**：
  
  命名格式：`/<层名>/<话题名>`，其中层主要以发布者的来源区分，包括以下三种：
    * `sim`：Gazebo 包（主要为 Gazebo Plugin ）
    * `algo`：算法模块
    * `core`：仿真核心的 ROS 包（has_core）

  例如：`/sim/racecar_state`

  如果话题是需要与 Gazebo 进行桥接的，建议统一 Gazebo 和 ROS2 中的话题名，并通过层名进行区分，然后在 `has_core/config/ros_gz_bridge.yaml` 中进行桥接配置。

  例如：Gazebo 中的话题名为 `/sim/racecar_state`，ROS2 中的话题名为 `/core/racecar_state`。

* **消息格式**：

  尽量使用 ROS2 标准消息类型和 `autoware_msgs` 中的消息类型。
  
  涉及到与 Gazebo 进行桥接通信的部分，尽量使用 ros_gz_bridge 支持的桥接消息格式（位于 `ros_gz_bridge/mappings.py`）。

### 2、配置使用：

配置文件主要分为两类：

* **用户配置**：默认在 `.config/` 目录下的 YAML 文件。

  配置文件的目录可以通过修改环境变量 `HAS_CONFIG_DIR` 来指定。仿真启动时会读取这些配置来控制仿真行为。用户可以通过 **手动** 或 **rqt GUI** 来在启动前修改这些配置。

* **系统配置**：位于 `src/` 中的各种配置文件。
  
  这些文件会在编译后被安装到 `install/` 目录下，并通过 ROS2 自带的 Find Package Share 机制进行读取。因此这些配置 **不允许在运行时进行任何修改** ，它们应当是运行时只读的。

新增的配置要严格按照上述两种的分类进行管理。

### 3、命名规范

* **文件命名**：
  * C++ 文件：使用大写字母开头的驼峰命名法，例如 `CurrentPosePubNode.cpp`。
  * Python 文件：使用小写字母和下划线分隔，例如 `validate_tracks.py`。
  
  * 特殊文件：
    * Gazebo 插件：以 `Plugin` 结尾，例如 `RacecarPlugin.cpp`。
    * ROS2 节点：以 `Node` 结尾，例如 `CurrentPosePubNode.cpp`。
    * 主函数（main）文件：以 `Main` 结尾，例如 `CurrentPosePubNodeMain.cpp`。
    * 配置文件：使用小写字母和下划线分隔，例如 `launch.yaml`。
  
  * 后缀：
    * C++ 头文件（不带实现）：`.h`
    * C++ 头文件（带实现）：`.hpp`
    * C++ 源文件：`.cpp`
    * launch 文件：`.launch.py`

* **函数命名**
  * C++ 函数：使用大写字母开头的驼峰命名法，例如 `PublishCurrentPose()`。
  * Python 函数：使用小写字母和下划线分隔，例如 `publish_current_pose()`。

* **变量命名**
  * C++ 变量：使用小写字母和下划线分隔，例如 `current_pose_pub`，类成员变量建议最后加上下划线，例如 `current_pose_pub_`。
  * Python 变量：使用小写字母和下划线分隔，例如 `current_pose_pub`。

## 其他建议

建议从 GitHub 上查阅官方 Gazebo 与 ROS2 集成开发包 ros_gz 的最新版本（注意切换到 Humble 分支）并依据其进行设计开发。

编辑器可以使用 Clangd，并指定其读取 ROS2 的编译配置文件 `compile_commands.json` 来获得更好的代码提示和错误检查，尤其是头文件查找的问题。

## 开发计划

* **仓库整理（本轮讨论定的待办）**：清理 git 仓库内的孤儿/废弃/过时内容，逐项执行前与用户确认：
  * **废弃包 `has_rqt_control`**：✅ 已完成（2026-09）：控制面板已并入 `has_rqt_launch`，整包删除（含构建清单与文档引用）
  * **孤儿死代码**：✅ 已完成（2026-09）：已删除 `has_core/app/GzLaunchNodeMain.cpp`（引用不存在的头）、`has_core/app/KeyboardControlNodeMain.cpp`（has_testing 有 Python 版）、`has_gazebo/.../control/reference.cpp`（引用仓库外 eufs_models）、`src/tools/track/track_generator/track_generator.py`（空 stub）、`has_rqt_control/.../ui/has_control_ui_old.py`（旧生成文件）
  * **文档索引与新鲜度**：`.agents/docs/README.md` 此前缺 vehicle-state-machine 链接（本次已补）；`has_gazebo/ProjectReview.md` 已重写为当前架构版并归档至 `.agents/docs/topics/has-gazebo-project-review.md`（✅ 已完成）；`CLAUDE.md` 的依赖包清单/`dependency.repos` 表述与现状不符
  * **`HPS_ws` 绝对路径残留**：`has_description/config/racecar.yaml`（neural_bundle_dir）、`has_testing/README.md`——随「工作区目录名更名」一并清理

* **tracks 的 user/default 双机制废除**：`user/` 目录长期空置（仅 .gitkeep），机制散在 `launch_gazebo.launch.py` 解析、`tracks/.gitignore`、track-editor 适配脚本等处；评估后删除并简化赛道名解析

* **赛道校验与部署方式加固**：`validate_tracks.py` 依赖 jsonschema（未装时静默降级，README 部署清单未含此依赖）；计划：README 补依赖、校验工具缺失改为硬失败、部署流程脚本化（依赖检查/环境自检），长期考虑 git 工作流或 CI

* **神经网络模型移除**：✅ 已完成（2026-09，直接删除不留分支）：`NeuralModel.cpp/.h`、`RacecarCorePlugin` 装配分支与 include、`racecar.yaml`/xacro 的 `neural_*` 配置、CMake 编译项全部移除；本地 `neural_dynamics/` 训练管线目录一并删除；设计文档归档于 `.agents/docs/archives/neural-model.md` 供未来参考

* **has_testing 处置评估**：`command_replay/recorder_node` 是当前唯一命令录制/回放手段（算法回归验证依赖），但 keyboard/random_teleport 等调试杂项使用率低；评估整包保留 / 精简 / 拆除，与用户确认后执行

* **通用工具层级梳理**：✅ 已完成（2026-09）：`track_json_viewer.py`（已有 track-editor 与 rqt track_viewer 替代）与 `track_generator.py` 空 stub 均删除；`LaunchConfig.hpp` 等公共工具归 has_core 属正确分层（has_gazebo 已跨包依赖），仅需文档明确边界

* **Agent 工作区规范化**：✅ 已完成（2026-09）：`.agents/` 统一工作区，规范唯一真源 `.agents/AGENTS.md`，根 `AGENTS.md` / `.codex/AGENTS.md` / `CLAUDE.md` 仅作指向；清理 `.codex/read-depos-as-reference.md` 等散落遗迹、归档根目录游离文档

---

* **优化整体配置机制**: 将配置文件进行统一管理并提供基础设施。

* **感知仿真**: 实现感知仿真功能，支持激光雷达、摄像头的仿真数据输出。

* **工作区目录名更名**（待办）：本地目录 `HPS_ws` → `HAS_ws`。涉及：
  * `~/.bashrc` 中 `source ~/HRT/Simulation/HPS_ws/scripts/setup.sh` 路径
  * 仓库内所有 `HPS_ws` 绝对路径引用（如 `has_description/config/racecar.yaml` 的 `neural_bundle_dir`、`has_testing/README.md` 示例、`.agents/docs/archives/neural-model.md` 等）

* **赛道旋转**：实现赛道的旋转功能，以支持不同角度的仿真测试。

* **轮胎可视化**：添加 joint，让 Gazebo 可以可视化轮胎的转向和旋转状态。

* **Gazebo GUI 相机**

* **编译优化**: 使用预编译头文件和静态链接等技术，提高编译速度。

* **算法话题噪声模型优化**

* **单边路径**