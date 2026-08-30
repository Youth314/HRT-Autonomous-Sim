# Neural Model Controller 使用说明

本文档说明 `racecar.yaml` 中与 `neural-model` 接入相关的配置字段含义，以及推荐的填写方式。

相关配置入口位于：

- [racecar.yaml](/home/youth/HRT/Simulation/__HAS_WS_KEEP__/src/has/has_description/config/racecar.yaml)
- [racecar.sdf.xacro](/home/youth/HRT/Simulation/__HAS_WS_KEEP__/src/has/has_description/xacro/racecar/racecar.sdf.xacro)

## 总体模式

`RacecarCorePlugin` 现在支持两种 controller 模式：

- `classic`
- `neural-model`

### `controller_mode`

位置：

```yaml
core_plugin:
  controller_mode: classic
```

含义：

- `classic`
  使用原有物理链路：
  `Executor -> Tire -> Dynamics`
- `neural-model`
  使用 `NeuralModelController`

默认值：

```yaml
controller_mode: classic
```

推荐：

- 如果只是正常使用现有仿真，保持 `classic`
- 只有在做 ghost 模型研究性闭环测试时才切到 `neural-model`

## neural-model 相关字段

下面这些字段仅在：

```yaml
controller_mode: neural-model
```

时生效。

### `neural_bundle_dir`

位置：

```yaml
core_plugin:
  neural_bundle_dir: ""
```

含义：

- 指向一个导出 bundle 目录
- controller 会优先把它当作神经模型的部署包入口

当前约定：

- 目录下默认应包含 `best.pt`
- 目录下默认应包含 `inference_spec.json`

推荐：

- 优先使用这个字段
- 不要在正常情况下同时手工拆开填写 checkpoint 路径和 spec 路径

示例：

```yaml
neural_bundle_dir: /home/youth/HRT/Simulation/__HAS_WS_KEEP__/src/has/has_gazebo/neural_dynamics/artifacts/export/run_20260511_231123
```

### `neural_model_path`

位置：

```yaml
core_plugin:
  neural_model_path: ""
```

含义：

- 指向模型 checkpoint 文件
- 当前默认文件名是 `best.pt`

使用时机：

- 主要作为显式覆盖项使用
- 当 `neural_bundle_dir` 为空时，可以直接单独指定 checkpoint 文件
- 当 `neural_bundle_dir` 非空时，它会作为 bundle 内 checkpoint 文件名覆盖项使用

推荐：

- 平时留空
- 优先让系统从 `neural_bundle_dir` 中自动定位 `best.pt`

### `neural_model_config_path`

位置：

```yaml
core_plugin:
  neural_model_config_path: ""
```

含义：

- 指向模型的推理元数据文件
- 当前默认文件名是 `inference_spec.json`

使用时机：

- 当 `neural_bundle_dir` 为空时，可单独指定完整 spec 路径
- 当 `neural_bundle_dir` 非空时，它会作为 bundle 内 spec 文件名覆盖项使用

推荐：

- 平时留空
- 优先使用 bundle 内默认 `inference_spec.json`

### `neural_python_executable`

位置：

```yaml
core_plugin:
  neural_python_executable: python3
```

含义：

- 指定运行 Python 推理 wrapper 时使用的解释器

当前实现说明：

- 现在的 `neural-model` 是研究阶段实现
- 每个仿真 tick 会调用一次 Python step wrapper
- 因此这个解释器必须能导入 `torch` 和 `neural_dynamics`

推荐：

- 如果系统默认 `python3` 已经具备依赖，保持默认值
- 如果你有单独虚拟环境，填解释器绝对路径，例如：

```yaml
neural_python_executable: /home/youth/HRT/Simulation/__HAS_WS_KEEP__/src/has/has_gazebo/neural_dynamics/.venv/bin/python
```

### `neural_history_length`

位置：

```yaml
core_plugin:
  neural_history_length: 10
```

含义：

- 指定 controller 内部 history buffer 的目标长度

注意：

- runtime 初始化后会校验 bundle 中的 `history_length`
- 如果这个配置和 bundle 不一致，controller 会告警
- 当前实际运行会以 bundle 中的 `history_length` 为准

推荐：

- 保持和训练配置一致
- 当前 ghost 模型应为：

```yaml
neural_history_length: 10
```

## classic 模式下的字段关系

当使用：

```yaml
controller_mode: classic
```

时，下面这些传统字段继续生效：

- `executor_model`
- `tire_model`
- `dynamics_model`

它们的含义不变：

- `executor_model`
  选择执行器模型
- `tire_model`
  选择轮胎模型
- `dynamics_model`
  选择动力学模型

如果 `controller_mode=classic`，所有 `neural_*` 字段都会被忽略。

## 最小示例

下面是一份最小的 `neural-model` 配置示例：

```yaml
core_plugin:
  controller_mode: neural-model

  executor_model: BicycleExecutorModel
  tire_model: DefaultTireModel
  dynamics_model: DefaultDynamicsModel

  neural_bundle_dir: /home/youth/HRT/Simulation/__HAS_WS_KEEP__/src/has/has_gazebo/neural_dynamics/artifacts/export/run_20260511_231123
  neural_model_path: ""
  neural_model_config_path: ""
  neural_python_executable: python3
  neural_history_length: 10
```

说明：

- `executor_model / tire_model / dynamics_model` 在 `neural-model` 模式下不会参与当前闭环推进
- 它们保留在配置中主要是为了兼容现有配置结构

## 当前限制

当前实现仍然是研究验证版本，主要限制有：

- 每个 tick 都会启动一次 Python 进程，性能较差
- 适合短时闭环验证，不适合直接做正式全程性能测试
- 如果 Python 环境缺依赖，`neural-model` 会运行失败

## 推荐测试顺序

1. 先确认 bundle 目录下包含：
   - `best.pt`
   - `inference_spec.json`
2. 再确认 `neural_python_executable` 对应环境里可用：
   - `torch`
   - `neural_dynamics`
3. 先做 `3-10` 秒短时测试
4. 短时稳定后，再逐步拉长测试时长
