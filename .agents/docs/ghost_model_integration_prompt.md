# Ghost Model Integration Prompt

你的任务是：在**不重构整个 HPS 项目**的前提下，尝试把当前已经训练得到的 `ghost_graph_v1` 模型接入现有系统做**研究性闭环测试**。

## 任务目标

目标不是正式替换现有 Gazebo 控制主链，而是完成一个最小可运行验证：

1. 能正确加载当前训练产物 `best.pt`
2. 能按训练时一致的输入格式组织推理输入
3. 能维护 runtime history buffer
4. 能输出下一时刻 ghost state
5. 能至少把 `pose_next` 接到当前系统里做短时测试

## 必须遵守的边界

- 不要大规模改动现有 HPS / Gazebo 主流程
- 不要擅自改变训练期输入特征顺序
- 不要把 `yaw` 当作普通 `[-pi, pi]` 角直接反复包裹，当前模型依赖 `yaw_unwrapped`
- 当前工作重点是“验证模型接口和闭环递推是否成立”，不是做最终工程化部署

## 当前训练产物

训练运行目录下已有：

- `best.pt`
- `epoch_XXXX.pt`
- `metrics_history.json`
- `session_summary.json`

优先使用：

- `best.pt`

## 当前模型类型

当前模型名：

- `ghost_graph_v1`

它是一个第一版可微 ghost 图实现，包含：

- `Executor Correction Net`
- `simplified physics backbone`
- `Dynamics Residual Net`
- `deterministic integrator`

## 推理输入定义

### 1. history

形状：

```text
[1, history_length, 5]
```

当前 `history_length`：

```text
10
```

每步特征顺序固定为：

1. `command_speed`
2. `command_angle`
3. `vx_body`
4. `vy_body`
5. `yaw_rate`

### 2. current_global

形状：

```text
[1, 3]
```

顺序固定为：

1. `x`
2. `y`
3. `yaw_unwrapped`

### 3. dt

当前训练配置默认：

```text
sample_dt = 0.02
```

如果运行时实际 dt 不同，测试阶段应明确记录，并注意这可能导致行为偏移。

## 推理输出定义

当前模型 forward 返回：

- `local_next`
  - `(vx_next, vy_next, yaw_rate_next)`
- `pose_next`
  - `(x_next, y_next, yaw_unwrapped_next)`
- `delta_u`
- `delta_s`
- `s_phys_next`

研究性接入时最少需要使用：

- `local_next`
- `pose_next`

## 建议内部状态

建议在运行时内部维护：

```text
ghost state = (x, y, yaw_unwrapped, vx, vy, yaw_rate)
```

其中：

- 写回位姿时可只使用 `(x, y, yaw_unwrapped)`
- 但递推时必须保留 `(vx, vy, yaw_rate)`

## 建议最小接入流程

1. 从当前系统获取：
   - 当前控制命令 `speed/angle`
   - 当前 ghost state
2. 维护一个长度为 `10` 的 history buffer
3. 按训练期一致顺序组装输入
4. 调用模型 forward
5. 读取 `local_next` 与 `pose_next`
6. 用 `pose_next` 尝试写回当前系统
7. 用 `local_next` 更新 ghost local state
8. 推进 history buffer

## 必须重点观察的现象

请优先检查：

- 短时轨迹是否连续
- `vx / vy / yaw_rate` 是否发散
- 起步阶段是否异常
- 闭环几十秒后是否明显漂移
- `yaw_unwrapped` 是否维护正确

## 重要限制

- 当前模型是在裁掉开头长静止段后的数据上训练的
- 当前训练以单步监督为主，没有 rollout 稳定性保证
- 当前还没有独立部署格式导出，优先考虑 Python / PyTorch 接入验证
- 当前没有额外归一化器导出逻辑，但后续若加入归一化，部署端必须同步

## 必须参考的文件

先阅读这些文件再动手：

1. 设计文档  
   [src/hps/hps_gazebo/neural_dynamics/hps_gazebo_ghost_differentiable_graph_design.md](/home/youth/HRT/Simulation/HPS_ws/src/hps/hps_gazebo/neural_dynamics/hps_gazebo_ghost_differentiable_graph_design.md)

2. 当前模型实现  
   [src/hps/hps_gazebo/neural_dynamics/src/neural_dynamics/models/ghost_graph.py](/home/youth/HRT/Simulation/HPS_ws/src/hps/hps_gazebo/neural_dynamics/src/neural_dynamics/models/ghost_graph.py)

3. 模型注册  
   [src/hps/hps_gazebo/neural_dynamics/src/neural_dynamics/models/registry.py](/home/youth/HRT/Simulation/HPS_ws/src/hps/hps_gazebo/neural_dynamics/src/neural_dynamics/models/registry.py)

4. 数据样本定义  
   [src/hps/hps_gazebo/neural_dynamics/src/neural_dynamics/datasets/torch_dataset.py](/home/youth/HRT/Simulation/HPS_ws/src/hps/hps_gazebo/neural_dynamics/src/neural_dynamics/datasets/torch_dataset.py)

5. 训练配置  
   [src/hps/hps_gazebo/neural_dynamics/configs/default.yaml](/home/youth/HRT/Simulation/HPS_ws/src/hps/hps_gazebo/neural_dynamics/configs/default.yaml)

## 期望产出

期望你产出的不是最终正式集成，而是：

1. 一个最小可运行接入方案
2. 清楚说明输入如何组织
3. 清楚说明输出如何回写
4. 一次短时闭环测试结果
5. 发现的问题和下一步建议

## 不需要做的事

- 不要重新设计训练框架
- 不要修改数据转换逻辑
- 不要重新定义模型输入输出语义
- 不要直接把它当作正式生产方案提交
