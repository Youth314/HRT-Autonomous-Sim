# 神经动力学模型 —— 历史归档（ghost model / NeuralModel）

> **状态：已归档（2026-09）**
>
> 本文件合并自原 `has_gazebo/` 下的三篇文档：
> `NeuralDynamicsPlan.md`（第一阶神经网络动力学计划）、`NeuralModelControllerDesign.md`（controller 模式设计）、`NeuralModelControllerUsage.md`（配置使用说明）。
>
> **项目现状**：`ghost_graph_v1` 研究性闭环测试**已完成**，但**效果不理想**，该方向已暂停。相关代码
> （`NeuralModel.cpp/.h`、`RacecarCorePlugin` 装配分支、`racecar.yaml` 配置）计划从 main 分支移除，
> 本归档保留设计与配置知识，供未来有条件重新开发时参考（建议开独立分支进行）。
>
> **注意**：文中的 `classic` 链路（`Executor -> Tire -> Dynamics` 三层）描述的是 2026-07 之前的旧架构，
> 已被重构移除；当前控制链为 `RacecarController -> VehicleModel`（Pacejka/DynamicBicycle），
> 见 `.agents/docs/topics/` 与 `has_gazebo/include/has_gazebo/racecar/control/README.md`。

---

## 1. 目标（原 NeuralDynamicsPlan §1）

第一阶段神经动力学项目的目标不是一次性替换整个仿真栈，而是：

- 围绕当前车辆控制链构建可训练的神经动力学基线
- 使用含控制命令与车辆位姿的实车 ROS2 数据
- 在线部署目标与当前 `RacecarCorePlugin -> RacecarController` 流程兼容

第一阶段是**混合模型**：轻量物理骨干保证基本稳定性，神经模块学习难以建模的残差效应；
训练离线完成，`has_gazebo` 只做导出后推理。

## 2. 数据与约束（原 §2）

已知数据：控制命令话题（语义对齐 `/algo/cmd`）、车辆位姿话题。

缺失的直接标签：轮速、实际转向角、轮胎力、执行器状态、IMU/轮速计/电机扭矩反馈。

结论：第一阶段不能依赖监督式中间物理状态，网络应对最终状态转移误差做优化，
同时保持内部结构受约束。

## 3. 建模决策（原 §3）

不做两种极端方案：

1. 纯黑盒端到端网络
2. 对当前公式链做无可学习残差的纯可微重写

选定方向：**结构化物理骨干 + 小学习增强模块**。第一阶段只引入两个可学习增强点：

1. 执行器校正模块（Executor Correction Net）
2. 动力学残差模块（Dynamics Residual Net）

轮胎层在第一阶段保持以物理驱动为主。

## 4. 初始架构（原 §4）

```text
history of cmd/state
        ↓
Executor Correction Net          # 学习命令→有效控制的偏差
        ↓
effective control
        ↓
Physics Backbone Step            # 简化自行车/单轨动力学，确定性一步转移
        ↓
physics-predicted next local state
        ↓
Dynamics Residual Net            # 补偿骨干未捕获的非线性
        ↓
corrected next local state
        ↓
deterministic integrator
        ↓
next global pose
```

内部状态用局部（车身）系而非全局位姿：`vx / vy / yaw_rate`；
积分后输出 `x / y / yaw`。理由：比全局位姿回归更易训练、更贴近动力学、
更易接入当前控制器更新循环。

## 5. 输入 / 输出定义（原 §5）

原始信号表（bag 转换后）：`t / cmd_speed / cmd_steer / x / y / yaw`。

由位姿差分估计：`vx_est / vy_est / yaw_rate_est`（车身系）。

网络输入：固定历史窗口 `N`，每帧特征 `(cmd_speed, cmd_steer, vx_est, vy_est, yaw_rate_est)`，
形状 `(N, 5)`。可选增量：`dt`、上一帧残差、路面摩擦等级等。

模型输出：`vx_next / vy_next / yaw_rate_next`，再经确定性积分重构 `yaw_next / x_next / y_next`。

## 6. 模块设计（原 §6）

**Executor Correction Net**：吸收转向死区、执行器滞后、命令缩放偏差。
输入命令历史 + 近期局部状态，输出 `cmd_speed_eff / cmd_steer_eff`，
残差式：`cmd_eff = cmd_raw + delta_cmd_nn`。首选小 MLP 或 GRU。

**Physics Backbone Step**：提供稳定运动先验，保持 rollout 物理受约束。
含简化单轨动力学与确定性一步积分。可学习参数（后验引入）：轴距、
前后轴到质心距离、质量、横摆惯量、简化侧偏刚度——首版可固定或初始化自
当前 `has_gazebo` 值并允许子集可训练。

**Dynamics Residual Net**：`state_next = state_next_physics + delta_state_nn`，
输出 `delta_vx / delta_vy / delta_yaw_rate`。首选小 MLP，输出做裁剪/软界保证稳定。

## 7. 网络形状建议（原 §7）

- **Option A（推荐起步）**：两个 2 层 MLP；历史展平输入（N=10 → 50 维），hidden 64→64。
  用于验证数据转换与基本可学习性。
- **Option B**：Executor 用 1 层 GRU + linear head；适用于命令延迟与时滞明显的实车数据。

## 8. 训练目标与损失（原 §8）

主目标：一步局部状态预测 `(vx_next, vy_next, yaw_rate_next)`。
次目标：确定性积分后的多步 rollout 一致性 `(x, y, yaw)`。

```text
L = w1 * local_state_loss + w2 * rollout_pose_loss
  + w3 * smoothness_regularization + w4 * residual_magnitude_regularization
```

组件：局部状态 MSE；`x/y` MSE；`yaw` 环绕角损失；残差过大惩罚。

## 9. 数据管线（原 §9）

离线管线，与 `has_gazebo` 运行时解耦：

1. ROS2 bag → 对齐表 → 局部状态表 → 窗口化样本 → train/val/test 划分 → 训练 → 导出
2. 中间存储建议 `parquet` 或 `npz`，避免重复训练时直接读 bag

## 10. 部署边界（原 §10）

训练侧：bag 解析、重采样与时间对齐、yaw unwrap、车身系转换、速度估计、数据集切片、训练、导出。

`has_gazebo` 侧：加载导出模型、喂运行时状态与命令历史、推理、写回控制流。

## 11. 演进计划（原 §11）

- Stage 1：混合模型（执行器校正 + 动力学残差）、固定或部分可训练物理骨干、仅离线训练
- Stage 2：可选可训练物理参数、更强时序模型（GRU）、rollout-aware 训练
- Stage 3：可选轮胎残差模块、更大范围替换传统管线

## 12. 控制器模式设计（原 NeuralModelControllerDesign）

引入 `neural-model` 控制器模式，不改变默认 classic 链。当时形态仅为代码骨架：

- 增加控制器抽象层，`NeuralModelController` 占位
- 保留 `Executor -> Tire -> Dynamics` 实现为 `classic`（注：2026-07 重构后已整体移除）
- 增加 SDF/YAML 参数：`controller_mode / neural_bundle_dir / neural_model_path /
  neural_model_config_path / neural_python_executable / neural_history_length`
- 未实际接入 PyTorch 推理

bundle 加载规则：优先 `neural_bundle_dir`；默认 checkpoint `best.pt`、
默认元数据 `inference_spec.json`；`neural_model_path` / `neural_model_config_path` 为显式覆盖。

## 13. 配置字段说明（原 NeuralModelControllerUsage，略经整理）

位置：`racecar.yaml` 的 `core_plugin:` 节。

- `controller_mode`：`classic`（默认）| `neural-model`
- `neural_bundle_dir`：导出 bundle 目录（含 `best.pt` + `inference_spec.json`），优先使用
- `neural_model_path`：checkpoint 路径，平时留空（bundle 自动定位）
- `neural_model_config_path`：推理元数据路径，平时留空
- `neural_python_executable`：推理 wrapper 解释器，须能导入 `torch` 与 `neural_dynamics`
- `neural_history_length`：history buffer 目标长度；runtime 校验与 bundle 一致，
  实际以 bundle 中 `history_length` 为准；ghost 模型为 10

**当时已知限制**：每 tick 启动一次 Python 进程、性能差，仅适合短时闭环验证；
Python 环境缺依赖会运行失败。

**推荐测试顺序（当时）**：确认 bundle 含 `best.pt` + `inference_spec.json` →
确认解释器可用 `torch` / `neural_dynamics` → 先 3–10 秒短时测试 → 稳定后逐步拉长。

---

*归档整理：三篇原文合并去重（2026-09），原文可经 git 历史找回。*