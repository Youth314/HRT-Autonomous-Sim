# Neural Dynamics Plan

## 1. Goal

This document defines the first-stage neural dynamics project for `has_gazebo`.

Current objective:

- do not replace the whole simulation stack at once
- build a trainable neural dynamics baseline around the current vehicle control chain
- use recorded real-world ROS2 data containing control commands and vehicle pose
- keep the online deployment target compatible with the current `RacecarCorePlugin -> RacecarController` flow

The first-stage target is a hybrid model:

- a lightweight physics backbone remains responsible for basic stability
- neural modules learn hard-to-model residual effects
- training is done offline
- `has_gazebo` only performs inference after the model is exported

## 2. Available Data and Constraint

Current known data:

- control command topic, semantically aligned with `/algo/cmd`
- vehicle pose topic

Current missing direct labels:

- wheel speed
- actual steering angle
- tire force
- actuator state
- IMU / wheel encoder / motor torque feedback

This means the first-stage model cannot rely on supervised intermediate physical states. The network should therefore optimize against final state transition error, while keeping the internal structure constrained.

## 3. First-Stage Modeling Decision

Two extreme approaches are not preferred as the initial implementation:

1. pure black-box end-to-end network
2. pure differentiable rewrite of the current formula chain with no learned residual

The chosen direction is:

`structured physics backbone + small learned enhancement modules`

The first stage should not add neural modules to every layer at once. To avoid underconstrained training, only two learnable enhancement points are introduced:

1. executor correction module
2. dynamics residual module

The tire layer remains mainly physics-driven in the first stage.

## 4. Proposed Initial Architecture

### 4.1 High-level graph

```text
history of cmd/state
        ↓
Executor Correction Net
        ↓
effective control
        ↓
Physics Backbone Step
        ↓
physics-predicted next local state
        ↓
Dynamics Residual Net
        ↓
corrected next local state
        ↓
deterministic integrator
        ↓
next global pose
```

### 4.2 Why local state instead of direct global pose

The model should learn local vehicle motion rather than absolute world pose.

Recommended internal state:

- `vx`
- `vy`
- `yaw_rate`

Recommended pose output after integration:

- `x`
- `y`
- `yaw`

Reason:

- easier to train than direct world-frame pose regression
- closer to vehicle dynamics
- easier to connect to the current controller update loop

## 5. Input / Output Definition

### 5.1 Raw recorded signals

Expected raw data table after bag conversion:

- `t`
- `cmd_speed`
- `cmd_steer`
- `x`
- `y`
- `yaw`

If the exact command semantics differ from speed and steer, rename later, but the structure should remain two control channels plus pose.

### 5.2 Derived training state

From pose differencing, estimate:

- `vx_est`
- `vy_est`
- `yaw_rate_est`

All velocity-like quantities should be represented in the vehicle body frame.

### 5.3 Network input

The first-stage model should consume a fixed history window of length `N`.

Per frame features:

- `cmd_speed`
- `cmd_steer`
- `vx_est`
- `vy_est`
- `yaw_rate_est`

Windowed input:

- shape `(N, 5)`

Optional later additions:

- `dt`
- previous model residual
- track slope / friction class if such data becomes available

### 5.4 Model output

The first-stage corrected next-state target should be:

- `vx_next`
- `vy_next`
- `yaw_rate_next`

Then a deterministic integrator reconstructs:

- `yaw_next`
- `x_next`
- `y_next`

This keeps the learned part focused on local dynamics rather than global coordinate accumulation.

## 6. Module Design

### 6.1 Executor Correction Net

Purpose:

- learn command-to-effective-control mismatch
- absorb steering deadzone, actuator lag, command scaling bias, and similar effects

Input:

- command history
- recent estimated local state

Output:

- `cmd_speed_eff`
- `cmd_steer_eff`

Recommended first version:

- small MLP or GRU
- output is residual-style correction around the raw command

Form:

```text
cmd_eff = cmd_raw + delta_cmd_nn
```

### 6.2 Physics Backbone Step

Purpose:

- provide stable motion prior
- keep the rollout physically constrained

Recommended contents:

- simplified bicycle / single-track dynamics
- explicit state transition from current local state and effective control
- deterministic integration for one step

Learnable physics parameters can be introduced later, for example:

- wheelbase
- front/rear axle distance to COG
- mass
- yaw inertia
- simplified cornering stiffness

The first version can either:

1. keep these parameters fixed
2. initialize them from current `has_gazebo` values and allow a subset to be trainable

### 6.3 Dynamics Residual Net

Purpose:

- compensate nonlinear effects not captured by the simplified backbone
- improve rollout accuracy without discarding the physical prior

Input:

- current local state
- effective control
- physics-predicted next local state

Output:

- `delta_vx`
- `delta_vy`
- `delta_yaw_rate`

Form:

```text
state_next = state_next_physics + delta_state_nn
```

Recommended first version:

- small MLP
- output clipped or softly bounded for stability

## 7. Suggested Initial Network Shapes

### Option A: simplest baseline

- Executor Correction Net: 2-layer MLP
- Dynamics Residual Net: 2-layer MLP
- input history flattened into one vector

Example:

- history length `N = 10`
- flattened input dim `10 x 5 = 50`
- hidden dims `64 -> 64`

Use when:

- the first goal is to verify data conversion and basic learnability

### Option B: slightly stronger temporal baseline

- Executor Correction Net: 1-layer GRU + linear head
- Dynamics Residual Net: MLP

Use when:

- command delay and temporal hysteresis are obvious in real data

### Recommended initial choice

Start with Option A first.

Reason:

- lowest engineering complexity
- easier debugging
- enough to validate the hybrid concept

## 8. Training Target and Loss

### 8.1 Primary target

One-step local-state prediction:

- `vx_next`
- `vy_next`
- `yaw_rate_next`

### 8.2 Secondary target

Multi-step rollout consistency after deterministic integration:

- `x`
- `y`
- `yaw`

### 8.3 Suggested loss composition

```text
L = w1 * local_state_loss
  + w2 * rollout_pose_loss
  + w3 * smoothness_regularization
  + w4 * residual_magnitude_regularization
```

Possible components:

- MSE on `vx_next`, `vy_next`, `yaw_rate_next`
- MSE on `x`, `y`
- wrapped angle loss on `yaw`
- penalty on excessively large residual corrections

## 9. Data Pipeline Plan

The training-side workflow should be independent of `has_gazebo` runtime code.

Recommended offline pipeline:

1. ROS2 bag -> aligned table
2. aligned table -> derived local-state table
3. local-state table -> windowed training samples
4. train / val / test split
5. train model
6. export inference model

Recommended intermediate storage:

- `parquet`
- or `npz`

Avoid reading ROS bag directly during repeated training iterations.

## 10. Deployment Boundary

Runtime deployment target inside `has_gazebo` should remain narrow.

Training side responsibilities:

- bag parsing
- resampling and timestamp alignment
- yaw unwrap
- body-frame conversion
- velocity estimation
- dataset slicing
- model training
- model export

`has_gazebo` responsibilities later:

- load exported model
- feed runtime state and command history
- run inference
- write corrected state back into the controller flow

## 11. Planned Evolution

Stage 1:

- hybrid model with executor correction + dynamics residual
- fixed or partly trainable simplified physics backbone
- offline training only

Stage 2:

- optional trainable physical parameters
- stronger temporal model such as GRU
- better rollout-aware training

Stage 3:

- optional tire residual module
- optional replacement of larger parts of the traditional pipeline

## 12. Current Open Questions

These items should be clarified before implementation:

1. exact semantic meaning of `/algo/cmd`
2. exact pose topic type and frequency in the real dataset
3. expected control delay between command and measured vehicle response
4. whether velocity estimation from pose is clean enough, or whether extra sensors exist
5. whether the first deployment should replace `DynamicsModel` only, or define a new controller path

