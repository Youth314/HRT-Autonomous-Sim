# AGENTS.md —— Agent 统一工作区与协作规范

本目录（`.agents/`）是仓库内**所有 AI 协作代理**（Claude Code、Codex、其他 agent 工具）的统一工作区与唯一规范源：

- `AGENTS.md` — 协作规范 + 项目知识速查（本文档，唯一真源，中文）
- `docs/` — **统一文档归档区**：仓库所有深度文档（团队指南 `guides/`、设计决策 `design/`、包内专题 `topics/`、历史归档 `archives/`）与 agent 相关文档，索引见 `docs/README.md`
- `tools/` — agent 自用的工具
- `scripts/` — agent 自用的脚本
- `skills/` — agent skill 定义

**约定**：所有 agent 相关的新内容一律放入本目录，不得散落在仓库其他位置；仓库所有 md 文档
（除根目录 README/README-DEV 与随代码分发的包内 README）统一归档到 `docs/`，新增文档必须先
在 `docs/README.md` 索引登记；根目录 `AGENTS.md` 及各工具入口文件（如 `.codex/AGENTS.md`、
`CLAUDE.md`）只保留指向本文件的指针。所有 agent 工具以本文档为协作规范与文档布局的唯一来源。

---

# 第一部分：项目知识速查（HAS）

## 1. 项目概述

**HRT Autonomous Sim (HAS)**——面向 HRT 无人系统组的基于 Gazebo Fortress (Ignition) 的仿真系统，
通过 `ros_gz` 与 ROS 2 Humble 联动，用于算法仿真验证与系统集成测试。

- 文档、提交信息、代码注释一律使用**中文**；对用户用中文交流，提交信息标题/描述用中文。
- 用户是软件工程专业学生：表达清晰通俗但不降低代码质量，可用专业术语但必要时简要解释；
  鼓励用工程化思路和工业级设计帮助用户学习。

## 2. 常用命令

所有工作流经由 `has` 命令（先 `source scripts/setup.sh` 注册，同时设置 `HAS_WS_PATH`、
`HAS_CONFIG_DIR`、`HAS_LOG_DIR` 等环境变量）：

```bash
has build                 # 重新生成 rqt UI、校验赛道 JSON，然后 colcon 全量构建
has build <pkg>           # 只构建指定包，如 has build has_rqt_launch（跳过赛道校验）
has run                   # ros2 launch has_bringup launch_has.launch.py use_gui:=true
has run --gui false       # 跳过 rqt 配置 GUI，直接读 .config/launch.yaml
has clean                 # 清理 build/ install/ 产物与 log/
```

- `has build` 流程：先由 `tools/ui2py.py` 重新生成 rqt UI 代码（`resource/*.ui` → `ui/*_ui.py`，
  仅 `has_rqt_launch`），再运行 `src/tools/track/validate_tracks.py`（赛道 JSON 的 schema + 语义
  校验，仅全量构建执行，任一错误终止构建），随后执行 colcon build（CMake 导出
  compile_commands）。全量构建包清单见 `scripts/tasks/build.sh` 的 `FULL_PACKAGES`。
- **没有自动化测试套件。未经用户要求，不要主动构建或运行仿真。**

赛道编辑器（`*.track.json` 独立 Web 编辑工具）：

```bash
cd tools/track-editor
npm install && npm run generate:project-config && npm run dev   # http://localhost:5173
```

## 3. 工作区布局

- `src/has/` — 仿真系统本体（通常的工作对象）：
  - `has_bringup` — 总 launch（`launch_has.launch.py`）与启动配置
  - `has_core` — 与 Gazebo 无关的核心逻辑：算法与仿真间的 ROS 2 接口节点、车辆状态机、
    桥接配置。节点类在 `src/topics/`、`src/racecar/`，每个可执行文件对应 `app/` 的
    `*Main.cpp`；`config/` 含节点配置与 `ros_gz_bridge.yaml`
  - `has_description` — Gazebo 静态资源：model、mesh、xacro、world，以及赛道目录
    `tracks/`（`*.track.json` 是唯一数据源；分 `default/` 系统赛道与 `user/` 自制赛道）
  - `has_gazebo` — Gazebo 插件（如 `RacecarCorePlugin`）与车辆动力学控制代码，
    包综述见 `.agents/docs/topics/has-gazebo-project-review.md`
  - `has_msgs` — 自定义 ROS 消息（如 `RacecarStateInfo`）
  - `has_rqt` — rqt GUI 插件：`has_rqt_launch`（启动前配置界面，活跃）；
    `has_rqt_control`（运行时控制面板，已并入 has_rqt_launch，**已废弃待清理**）。
    UI 流程：Qt Designer 改 `.ui` → `tools/ui2py.py` 转 `ui/*_ui.py` → 插件类实现逻辑。
    主题 = BreezeStyleSheets（vendor 在 `has_rqt_launch/vendor/`，MIT + Material 图标
    Apache，无 pip 依赖），默认 `dark-blue`，可用 `HAS_THEME` 环境变量切换
  - `has_testing` — 测试/回放基础设施（Python）：`command_replay_node` /
    `command_recorder_node` 录制回放 `/command` trace（CSV）
- `src/` 其余部分 — 依赖包（`autoware_msgs`、`cam_msgs`、`can_msgs`、`control`、`hpl`、
  `ins_msgs`、`jsk_recognition`、`lidar_msgs`、`lidar_slam`、`serial` 等），**手动拉取**后置于
  此，**视为只读参考**，不要修改。
- `scripts/` — `setup.sh`（环境变量 + `has` 注册）、`has.sh`（命令分发）、`common.sh`、
  `tasks/{build,run,clean}.sh`
- `src/tools/` — 构建期/开发辅助脚本：`track/validate_tracks.py`、`vehicle/validate_vehicle_config.py`
- `tools/track-editor/` — 独立 React Web 赛道编辑器，独立于 ROS 构建体系
- `.config/` — 本地用户配置（`launch.yaml`），不纳入版本管理
- `.agents/` — 本工作区（本文档 + 统一文档归档）

## 4. 赛道数据流

赛道以 `*.track.json` 编写（经 track-editor），存于 `src/has/has_description/tracks/`。
该 JSON 是**唯一数据源**，运行时各处直接消费：world 生成由 xacro 直接加载（JSON 是合法
YAML 子集），C++ 侧统一经 `TrackProvider`（`has_core/include/has_core/common/README.md`）
访问——**禁止 ad hoc 直接解析**。`has build` 全量构建时先校验每个赛道文件（schema + 语义），
出错即终止。

## 5. 话题命名与 Gazebo 桥接

话题名 `/<layer>/<topic>`，layer 标识发布者：

- `/sim/...` — Gazebo 插件
- `/algo/...` — 算法模块
- `/core/...` — has_core 节点

示例：`/sim/racecar_state`。跨 Gazebo/ROS 2 桥接的话题，两侧保持同名（以 layer 区分），
并在 `src/has/has_core/config/ros_gz_bridge.yaml` 注册。优先使用 ROS 2 标准消息与
`autoware_msgs` 类型；**桥接话题必须使用 `ros_gz_bridge` 支持的类型**
（`ros_gz_bridge/mappings.py`），自定义消息无法跨桥。

## 6. 配置的两类严格分类

1. **用户配置**（launch config）：`${HAS_CONFIG_DIR}/launch.yaml`，启动前可手动或经 rqt GUI
   编辑。路径必须来自 `HAS_CONFIG_DIR` 环境变量——**禁止硬编码**。此规则**仅**适用于
   launch 配置。
2. **系统配置**：`src/` 包内的 YAML（如 `has_core/config/lidar_output_pub.yaml`），安装到
   `install/` 后经 ROS 2 package-share 机制读取。运行时**只读**，**禁止**经 `HAS_CONFIG_DIR`
   解析。

新增配置必须归属这两类之一。

**随机发车位姿**（设计见 `.agents/docs/design/random-start-pose.md`）：
- 用户配置：`track.start_pose_random`（`enabled` 预留、`seed` ≥0 可复现），由
  `randomize_start_pose_node` 读取。
- 系统配置：`has_core/config/start_pose_random.yaml`（采样范围，GUI「配置」按钮打开）。
- 随机化覆写 `track.start_pose`，因此**必须由调用方在启动前显式触发**（GUI「随机初始化
  位姿」按钮 / headless `--once`），launch 内无屏障。

## 7. 代码规范速查（详细规范见 README-DEV.md「开发规范」）

- C++ 文件/类/函数：`UpperCamelCase`；后缀约定：Gazebo 插件 `Plugin`、ROS 2 节点 `Node`、
  主文件 `Main`（如 `CurrentPosePubNodeMain.cpp`）
- C++ 头文件：`.h`（仅声明）/ `.hpp`（含实现）；源文件 `.cpp`
- Python 文件/函数/变量与配置文件：`snake_case`
- C++ 变量：`snake_case`；类成员以尾下划线结尾（`current_pose_pub_`）
- launch 文件：`*.launch.py`

---

# 第二部分：协作规范

## 1. 交流方式

- 用户是软件工程专业学生，而不是专业开发人员。
- 请使用清晰、通俗但不降低代码质量的表达方式。
- 可以使用专业术语，但需要在必要时进行简要解释。
- 鼓励使用工程化思路和工业级设计来帮助用户学习。

## 2. 基本工作原则

- 在修改代码前，必须先理解当前项目结构和已有代码风格。
- 优先进行小步修改，而不是一次性大规模重构。
- 对于较大任务，应拆分步骤，仅完成当前要求的部分。
- 不要修改与当前任务无关的文件。
- 未经用户要求，不要自动进行编译或测试。

以下情况必须先询问用户，而不是直接修改：

- 存在不确定性。
- 涉及架构修改。
- 可能影响安全性、可维护性或合理性。
- 用户描述与实际代码不一致。
- 需要修改未明确要求的内容。

## 3. 代码规范

- 必须参考工作空间根目录 `README-DEV.md` 中的代码规范（速查见本文档第一部分 §7）。
- 新生成的代码应尽量符合同类型已有文件的风格。
- 不要随意修改用户已有命名；如发现命名不规范，可以提出建议，不要直接修改（除非用户明确要求）。

## 4. 注释规范

- 对已有文件，尽量保持原有注释风格和详细程度。
- 在重要逻辑前添加简要流程说明。
- 对函数、方法、重要变量添加简要说明。
- 简单 getter/setter 可以不额外添加注释。
- 对成员变量较多的类，应按模块分组，并在每组前添加说明注释。
- 如果逻辑过大，应提示用户，并建议创建独立文档说明（归档至 `.agents/docs/`）。

## 5. 修改行为约束

除非用户明确要求，否则不要主动添加：

- 错误处理。
- 日志输出。
- 安全性处理。
- 性能优化。
- 架构调整。

如果认为这些修改是必要的：

- 必须先说明原因。
- 等待用户确认后再修改。

## 6. 输出与总结要求

每次代码修改后，必须说明：

- 修改了什么。
- 为什么这样修改。

对于较大任务，需要额外提供：

- 已完成内容总结。
- 剩余 TODO。
- 中文 commit 标题。
- 中文 commit 描述。

## 7. 项目特殊规则

### 7.1 启动配置读取

- 启动配置通过 `has_rqt` / `has_rqt_launch` 可视化编辑。
- 启动配置文件路径必须通过环境变量 `HAS_CONFIG_DIR` 获取。
- 实际配置文件路径为 `${HAS_CONFIG_DIR}/launch.yaml`。
- 禁止使用硬编码路径读取启动配置。

### 7.2 其他配置文件

- `HAS_CONFIG_DIR` 规则仅适用于启动配置。
- 其他节点配置文件，例如 `lidar_output_pub.yaml`，必须通过 ROS 2 install / package share directory 机制读取。
- 其他节点配置文件不使用 `HAS_CONFIG_DIR`。

## 8. 重构规则

- 重构任务不要求一次完成。
- 可以分阶段进行，并逐步适配相关文件。
- 优先完成用户当前明确要求的部分。

---

> 本文档由原 `.codex/AGENTS.md` 协作规范（2026-09 迁移）与原 `CLAUDE.md` 项目知识
> （2026-09 合并，修正 dependency.repos/has_rqt_control/神经文档等过时描述）整合而成。