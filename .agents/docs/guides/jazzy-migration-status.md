# Jazzy 迁移现状

## 目标与范围

- **双版本并行**：同一份源码在本机 Humble 与工作站 Jazzy 均可构建运行，迁移完成后双版本可切换。
- **范围**：仅 has 相关包（`src/has/` 7 包 + `scripts/` + 文档）；
  嵌套消息包（autoware_msgs 等 5 个）作为编译依赖随编译不修改；
  control / lidar_slam / serial 等不进入构建集。
- 开发与验证流程见 [双机迁移开发流程](jazzy-migration-workflow.md)。

## 分支状态

迁移工作集中在 `feature/ros2-jazzy-migration`（12 个提交，未合并 main）。

**改动主题**（按功能归类）：

| 主题 | 涉及 | 内容 |
|---|---|---|
| 依赖声明补全 | has_core | 7 处 target 补 `ament_index_cpp`（Jazzy 依赖解析更严格，Humble 行为不变） |
| Gazebo 双版本改造 | has_gazebo | CMake 按 ROS_DISTRO 门控（ignition-*/gz-*）、消息头换 `gz/msgs`、插件注册兼容头、日志宏 shim（`gz_log.hpp`）、显式 msgs include |
| world/launch 门控 | has_description / has_core | `base.sdf.xacro` 的 `gz_flavor` 参数（fortress/harmonic 五组系统插件名）、`launch_gazebo.launch.py` 按 ROS_DISTRO 传参 |
| 数据清理 | has_description | 删除 schema 违规的 `new.track.json`（Humble 漏检、Jazzy 完整校验暴露）；ground_plane 移除非标准 `<type>` 元素 |
| 关闭/服务门控 | has_rqt / scripts | rqt 停止/暂停与 dev_sim.sh 的 ign/gz 命令与消息命名空间按版本选择 |
| 关闭可靠性 | has_rqt / has_description / has_bringup | 停止收敛确认（等待 launch 树退出后才算完成）；racecar 去 `-allow_renaming` 并显性报错；rqt 关窗时外层 launch 整体退出 |
| 文档 | .agents/docs / README-DEV | 双机开发流程、headless 指南补双版本差异与踩坑 |

## 验证现状

| 项 | Humble（本机） | Jazzy（工控机） |
|---|---|---|
| 全量编译 | 通过（has 包重编回归） | 19 包全通过 |
| `has build` 链路 | 通过 | 通过（UI 生成 + 赛道校验） |
| 无头冒烟：odom 频率 | 496.7 Hz | 499.9 Hz |
| 无头冒烟：RTF | 1.0 | 0.9997 |
| 无头冒烟：插件加载 | 正常 | 三插件加载成功 |
| GUI 冒烟 | 正常 | 已人工验证 |
| 停止后进程残留 | 零残留（无头路径） | 零残留（无头路径） |

**已修复的 Jazzy 差异问题**：SDF `<type>` 非标元素警告、`ign` 命令缺失导致关闭失败、
`has` 函数无法跨子 shell 使用（文档化）、launch 语法遗留。

## 已记录但仍未收敛的问题

1. **偶发"车自走"**：GUI 第二次启动仿真时偶发（无法稳定复现）。代码审查结论：
   设计内无自动发车路径（状态机/planning/gz 插件均需显式 START）；怀疑与关闭/重启
   重叠窗口及 DDS 僵尸记录竞争有关，属"生命周期不收敛"类问题，计划由编排层治理。
2. **话题僵尸现象**：关闭后 `ros2 topic list` 曾出现大量话题且发布者未知
   （`_NODE_NAME_UNKNOWN_`、`Topic type hash: INVALID`），`/dev/shm` 存在 FastDDS
   共享内存段残留（强杀进程后 FastDDS 已知行为）；清理与自检纳入编排层 U3。
3. **GUI 旧实例**：工控机上旧代码启动的 rqt 实例需重开才能加载最新修复。

## 合并门槛（G1-G4）

| 门槛 | 内容 | 状态 |
|---|---|---|
| G1 | P0 关闭可靠性修复完成并在工控机复测 | 代码完成；待用户最终 GUI 复测确认 |
| G2 | README 双版本说明 + 迁移笔记归档（含对照表与踩坑） | 本文档 + README 更新待补 |
| G3 | 工控机最后一遍全量复跑（build + 无头 + GUI） | 待用户确认 |
| G4 | 本机 Humble 全量回归 | 待跑 |

全部通过后 `merge --no-ff` 合入 main。

## 与架构调整的衔接

- 迁移分支保持"纯迁移 + 止血修复"；架构调整（编排层/服务化）在合并 main 后新分支进行，规划见 [编排层计划](../design/orchestrator-plan.md)。
- 迁移中暴露的"生命周期收敛"缺陷是架构调整的直接输入（见该计划背景章节）。