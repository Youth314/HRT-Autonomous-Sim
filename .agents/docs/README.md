# HAS 深入文档

本目录（`.agents/docs/`）是仓库的**统一文档归档区**：承载 README-DEV 之外的深度内容，

- `guides/`：**操作指南**——"怎么做某件事"，与具体历史背景无关，可长期复用。
- `design/`：**设计决策记录**（ADR，Architecture Decision Record）——"为什么是现在这样"，记录背景、备选方案、决定与后果，防止设计知识流失。
- `topics/`：**包内专题文档**——随代码包迁移过来的架构说明、工具文档、包综述。
- `archives/`：**历史归档**——已完成/已暂停项目的设计知识，供未来参考。

## 索引

### 指南

- [碰撞调试指南](guides/collision-debug.md)：碰撞体/接触点的可视化方法、Gazebo 命令行调试工具、headless 复现测试套路
- [启动链路指南](guides/launch-chain.md)：两条启动路径、配置流向、优雅关闭三种方式
- [无头自动化仿真验证指南](guides/headless-verification.md)：实现→构建→运行→验证→清理的可重复闭环（临时配置目录、日志捕获、`/server_control` 优雅关闭、验证脚本）
- [新增话题节点指南](guides/add-topic-node.md)：在 has_core 新增可配置话题发布节点的端到端流程（launch + rqt + 配置 + 文档）
- [Jazzy 双机迁移开发流程](guides/jazzy-migration-workflow.md)：Humble/Jazzy 双版本并行开发的机拓扑与分工、代码同步、开发循环、工作站环境清单、验证标准与风险预案
- [Jazzy 迁移现状](guides/jazzy-migration-status.md)：迁移分支改动主题、双侧验证数据、遗留问题、合并门槛与衔接

### 设计决策

- [节点生命周期与受控关闭设计](design/managed-node-lifecycle.md)：ManagedNode 轻量生命周期、`~/shutdown` 服务与进程组 SIGINT 的取舍（备选方案与后果）；基类同时承担系统配置统一加载（`LoadPackageYaml` 等，原 NodeConfig 已并入）
- [车辆状态机补全设计](design/vehicle-state-machine.md)：完赛/EBS 检测与通用制动路径、状态消息双通道（String 跨桥 + has_msgs 富消息）、GUI 配置接线与统计接口设计
- [锥桶碰撞检测设计](design/cone-collision-detection.md)：contact sensor 方案的完整约束推导与最终形态（为什么锥桶是"无重力大质量动态体"等）
- [车辆坐标系系统设计](design/coordinate-system.md)：车辆局部坐标系约定（CG/base_link 参考系）、全部局部相对位置、TF 树、racecar.yaml 唯一真源与消费端同步机制、全局 world↔map 深审挂起项
- [/INSOutput 数据接口设计](design/ins-output-data-interface.md)：`INSOutputPubNode` 模拟 Asensing INS570D 的消息字段契约（各字段坐标系/单位/符号）、三方消费者换算证据、`ins_output_pub.yaml` 七段配置（含实车实测的噪声/量化/时序模型）与已知边界
- [时间戳系统设计](design/timestamp-system.md)：各话题时间戳来源盘点（sim vs 墙钟）、foxglove 点云瞬移根因、全链路 sim 时间统一方案
- [新老仿真功能对比与迁移取舍](design/legacy-sim-comparison.md)：与老仿真（Simulation_ws / EUFS 魔改版）的逐项功能对比，列出值得吸收的功能（含源文件位置与迁移建议）、不带过来的糟粕与理由、两代共同缺口、算法接口对照表
- [TrackProvider 设计与实施计划](design/track-provider-plan.md)：赛道信息统一门面——三坐标系模型、API 蓝图、已定决策与分期实施清单
- [随机发车位姿设计](design/random-start-pose.md)：`randomize_start_pose_node` 机制——写 launch.yaml 单点落盘、蓝图 vs 有效位姿、为什么 launch 内做不了屏障（Humble 局限）、GUI 按钮与 headless `--once` 两种触发
- [赛道中线流水线计划](design/centerline-pipeline-plan.md)：文件只存线（path）、TrackProvider 运行时采样的设计与曲线契约、editor 编辑体验与消费端分期（第 1、2 期已完成）
- [track-editor 第 3 期工作简报](archives/track-editor-phase3-brief.md)：中线编辑功能的阶段性交接材料——必读文件索引、已定决策、工作项（工作已完成，归档供参考）
- [编排层与前后端分离计划](design/orchestrator-plan.md)：系统生命周期统一编排（Orchestrator 状态机 + 有序关闭 + 收敛自检）、命令/状态服务化、UI 降级为服务调用者；背景源于迁移期暴露的关闭不收敛问题

### 包内专题（topics/）

- [has_gazebo 包综述（当前架构版）](topics/has-gazebo-project-review.md)：插件构成、控制链（RacecarController → VehicleModel）、模型注册表与装配、数据结构、CorePlugin 职责、架构取舍说明
- [lidar_output_pub 架构说明](topics/lidar_output_pub_architecture.md)：节点架构、地图来源、配置与唯一真源约束
- [sense_cone_bbox_pub 架构说明](topics/sense_cone_bbox_pub_architecture.md)：节点架构、地图来源、配置与唯一真源约束
- [track-editor 用户文档](topics/track-editor-usage.md)：赛道编辑器使用说明
- [track-editor 开发文档](topics/track-editor-development.md)：代码结构、扩展约定
- [track-editor API 文档](topics/track-editor-api.md)：领域接口契约，供算法/脚本/外部调用参考

### 历史归档（archives/）

- [神经动力学模型归档](archives/neural-model.md)：ghost_graph_v1 神经整车模型的完整设计/配置知识——研究性已完成但效果不理想，代码已从 main 移除，留档供未来分支开发参考

### 独立工具（自带 README，文档留在包内）

- 实车数据与仿真验证：`tools/bag_ins_analysis/`——lidar_slam_bag `/INSOutput` 提取/分析
  工具链（量化步长、AR(1) 噪声参数、时序特征）与单节点仿真输出验证脚本
  （mock odom + `ins_output_pub_node`，无需 Gazebo）
- 数学规格契约（不归档）：`src/has/has_core/schemas/track_path_spec.md`——赛道中线曲线的跨语言数学规格，被代码/工具直接引用，须随 schema 同步（track-editor 持有适配脚本单向同步的副本，不手改）

## 写作约定

- 文件名：小写连字符（如 `collision-debug.md`）；正文中文
- 指南写"步骤 + 命令 + 注意事项"；设计记录写"背景 → 备选 → 决定 → 后果"
- **禁止历史记录**：除非涉及踩坑（踩过的坑、缺陷、教训），否则一律不允许写历史记录
  （如"某年某月做了某事""之前 XX 是 YY，后来改成 ZZ""演进 v1→v2"等）；
  文档只描述**当前状态与使用方式**。
- **踩坑记录也只记有用的部分**：只保留结论、原因与规避方法（能防止再踩即可），
  不保留过程流水账、时间线、中间尝试。
- 新文档创建后在本索引和 README-DEV 的"深入文档"一节补充链接
- 新增/迁移文档一律放在本目录（`.agents/docs/`）下，按上述分类归位；不得重新散落到包内或仓库其他位置（包内仅允许保留随代码分发的 README）