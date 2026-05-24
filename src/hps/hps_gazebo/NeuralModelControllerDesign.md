# Neural Model Controller Design

## Goal

Introduce a new controller-level mode named `neural-model` without changing the default classic control chain.

The current scope is only a code skeleton:

- add a controller abstraction layer
- preserve the existing `Executor -> Tire -> Dynamics` implementation as `classic`
- add a `NeuralModelController` placeholder
- add SDF / YAML parameters for future runtime model loading

This change does **not** yet wire PyTorch inference into Gazebo.

## Modes

### `classic`

The original chain remains unchanged:

1. `ExecutorModel::Step(dt)`
2. `TireModel::Step(dt)`
3. `DynamicsModel::Step(dt)`
4. write back `RacecarDynamics`

This remains the default mode.

### `neural-model`

The new controller is a sibling implementation selected by:

```xml
<controller_mode>neural-model</controller_mode>
```

Current responsibilities:

- own a future ghost-model runtime state container
- own a future history buffer container
- receive `ControlCommand`
- preserve and write back a compatible `RacecarDynamics`
- expose the same `Update()` / debug snapshot surface as the classic controller

Current limitation:

- no actual neural inference is executed yet
- enabling this mode today will use a placeholder no-op dynamics path

## New Parameters

These parameters are accepted by `RacecarCorePlugin`:

- `controller_mode`
- `neural_bundle_dir`
- `neural_model_path`
- `neural_model_config_path`
- `neural_python_executable`
- `neural_history_length`

Only `controller_mode=neural-model` consumes the `neural_*` fields.

Current bundle-loading rule:

- prefer `neural_bundle_dir`
- default checkpoint file inside bundle: `best.pt`
- default metadata file inside bundle: `inference_spec.json`
- `neural_model_path` / `neural_model_config_path` remain as explicit overrides

## Code Layout

Added files:

- `include/hps_gazebo/racecar/control/IRacecarController.h`
- `include/hps_gazebo/racecar/control/NeuralModelController.h`
- `src/racecar/control/NeuralModelController.cpp`

Updated files:

- `RacecarCorePlugin`
- `RacecarController`
- racecar YAML / SDF configuration

## Next Integration Step

The next implementation stage should wire `ghost_graph_v1` into `NeuralModelController`:

1. load config and checkpoint
2. build the history tensor in training order
3. maintain internal `(x, y, yaw_unwrapped, vx_body, vy_body, yaw_rate)`
4. run inference every tick
5. convert model outputs back into `RacecarDynamics`
