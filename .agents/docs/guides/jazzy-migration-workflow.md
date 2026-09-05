# Jazzy 双机迁移开发流程

## 目标与范围

- **双版本并行**：本机（Humble）保持日常开发，工作站（Jazzy）承担迁移开发与验证；
  同一份源码在两个环境均可构建运行，迁移完成后双版本可切换。
- **迁移范围**：仅 has 相关包（`src/has/` 7 包 + `scripts/` + 文档）；
  `src/` 下的嵌套消息包（autoware_msgs、can_msgs、ins_msgs、lidar_msgs、
  jsk_recognition_msgs + jsk_footstep_msgs）作为编译依赖随编译，不修改其代码；
  control / lidar_slam / serial / cam_msgs / jsk_rviz_plugins_w 等不进入构建集、不适配。

## 双机拓扑

| 角色 | 机器 | 环境 |
|---|---|---|
| 日常开发、代码修改、Humble 回归 | 本机（youth-Legion-Y7000P） | 22.04 + ROS 2 Humble |
| 迁移开发与验证 | 工作站（hrt@192.168.5.43，HP Z2 Mini G9，16 核 / 62GB） | 24.04.3 + ROS 2 Jazzy desktop |

SSH 连接：`ssh hrt@192.168.5.43`（免密）。
agent 会话因沙箱只读无法维护 `known_hosts`，连接时附加
`-o UserKnownHostsFile=/dev/null -o StrictHostKeyChecking=no`。

## 角色分工

- **agent**：工作站全部命令行操作（构建、运行、数据采集、诊断、回传日志）；
  本机代码修改与 Humble 回归编译；修复迭代循环。
- **用户**：需 sudo 的操作（未配 NOPASSWD 前由用户执行）；GUI 观察
  （rqt 配置窗、Gazebo 窗口）；行为差异的决策仲裁。

## 代码同步

- **主仓库**：迁移改动在 `feature/ros2-jazzy-migration` 分支，main 保持绿
  （Humble 可用基线）。本机改 → commit → push 内网 → 工作站 pull →
  构建验证 → 回传日志 → 修复循环；全绿后合并 main。
- **内网 git**：`http://47.104.22.120/hrt26d/autonomous/<repo>.git`（HTTP 凭据认证，
  工作站需配置凭据存储）。
- **嵌套仓库（10 个）**：迁移期只读；工作站一次性 clone/rsync 到 `~/HPS_ws/src/`；
  内网 git 不可达时退化为 rsync 整目录同步。

## 开发循环

1. 本机修改 has 代码（机械迁移点：`ignition/msgs` → `gz/msgs` 头、
   插件注册宏 include、日志宏 shim、CMake 探测式 find_package、xacro 双版本门控）。
2. 本机 Humble 快速回归：`colcon build --packages-select <改动包>`，确认未破坏 Humble。
3. commit + push 迁移分支。
4. 工作站 `git pull` + `colcon build`（Jazzy）。
5. 失败 → 取工作站编译日志 → 本机修复 → 重复；直至全绿。
6. headless 冒烟：工作站 `has run --gui false`（gazebo_headless=true），
   采集 `/sim/odom`、`/sim/world_stats`、`/clock` 等话题数据。
7. 行为对照：Humble 基线（本机同赛道）vs Jazzy 数据——odom 频率、锥桶碰撞事件、
   圈数计数、RTF、时钟同步，逐项记录差异与结论。
8. GUI 冒烟（用户执行）：工作站运行 `has run`，rqt 配置 → 启动仿真 → 操控车辆，走通一次。

## 工作站环境清单

**已就绪**：Ubuntu 24.04.3、ROS 2 Jazzy desktop（rqt/rviz2 全套）、
git / colcon / cmake / g++ / Python 3.12、内网 git 服务器可达、SSH 免密。

**缺口**（需 sudo，用户执行或配 NOPASSWD 后 agent 执行）：

```bash
sudo apt install ros-jazzy-ros-gz      # ros_gz 桥接 + gz-sim8（Gazebo Harmonic）
sudo apt install ros-jazzy-xacro       # has_description 世界生成依赖
sudo apt install pyqt5-dev-tools       # pyuic5，has_rqt UI 代码生成
```

**内网 git 凭据**（用户执行一次）：

```bash
git config --global credential.helper store
# 之后首次 pull/push 时输入内网 git 账号密码，后续免输
```

**源码同步**：主仓库 clone 迁移分支 + 10 个嵌套仓库
（`ins_msgs`、`lidar_msgs`、`autoware_msgs`、`cam_msgs`、`can_msgs`、`serial`、
`hpl`、`jsk_recognition`、`control`、`lidar_slam`）到 `~/HPS_ws/src/`。

## 验证判定标准

1. 同一份代码：本机 Humble 编译通过 + 工作站 Jazzy 编译通过。
2. 工作站无头跑通：Gazebo 加载世界、插件日志无 error，
   `/sim/odom`、`/sim/world_stats`、`/clock` 数据正常流动。
3. 行为对照表完成，每项差异有结论（正常 / 可接受 / 已修复）。
4. GUI 流程（rqt → 启动仿真 → 操控车辆）人工走通一次。

## 风险与预案

| 风险 | 预案 |
|---|---|
| 工作站 SSH / 内网不可达 | 本机 `ros:jazzy-ros-base` 容器做无头验证兜底 |
| sudo 不便 | 配置 NOPASSWD；或 sudo 命令由用户代理执行 |
| 嵌套仓库同步遗漏 | 10 个仓库清单核对，`src/` 结构与本机 diff 校验 |
| 行为差异悬而未决 | 记录差异清单，用户仲裁后决定接受或修复 |