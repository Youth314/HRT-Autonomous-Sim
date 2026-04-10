# HRT Perception Sim (HPS)

## 📌 Overview

**HRT Perception Sim (HPS)** 是一个基于 Gazebo Fortress 的仿真系统，通过 ros_gz 实现与 ROS 2 的联动，主要用于 HRT 无人系统组算法的仿真验证与系统集成测试。

系统目标：

* 提供稳定的仿真运行环境
* 解耦仿真系统与算法模块
* 支持可视化配置（rqt）
* 支持快速启动与批量实验

---

## 🧱 System Architecture

系统由多个 ROS 2 软件包组成，职责清晰划分如下：

### 1. `hps_bringup`

* 系统统一入口
* 管理 launch 流程
* 控制是否启用 GUI 配置
* 启动各核心模块

---

### 2. `hps_core`

* 仿真系统核心（ROS 2 层）
* 负责：

  * 仿真系统 ↔ 算法模块通信桥接
  * 数据发布 / 订阅管理
  * 运行状态监控
* **设计约束：**

  * 仅依赖 ROS 2 和通用第三方库
  * 不允许包含 Gazebo 相关实现

---

### 3. `hps_description`

* 资源包（纯静态资源）
* 包含：

  * 模型（model）
  * 网格（mesh）
  * 材质等资源
* 安装至 ROS 2 `share` 目录，通过 `FindPackageShare` 使用

---

### 4. `hps_gazebo`

* Gazebo 相关实现
* 包含：

  * Gazebo 插件（system / sensor plugins）
  * 世界文件（SDF）

---

### 5. `hps_rqt`

* rqt 插件集合
* 当前功能：

  * Gazebo 启动参数可视化配置 UI
* 后续可扩展：

  * 运行状态监控
  * topic 可视化
  * 控制面板

---

### 6. 其他依赖包

* `hps_msgs`：自定义消息定义
* 其他接口：

  * Autoware 相关消息等

---

## 🚀 Launch Workflow

### Step 1：环境初始化

```bash
source setup_envs.sh
source install/setup.bash
```

（后续可封装为一键启动脚本）

---

### Step 2：启动系统

```bash
ros2 launch hps_bringup launch_hps.launch.py
```

---

### 启动参数

| 参数        | 说明             |
| --------- | -------------- |
| `use_gui` | 是否启用 rqt 可视化配置 |

---

### 启动模式

#### 🟢 GUI 模式

```bash
use_gui:=true
```

* 启动 rqt 配置界面（来自 `hps_rqt`）
* 用户通过 UI 修改仿真参数
* GUI 负责写入配置文件
* 再触发仿真启动

---

#### 🔵 无 GUI 模式

```bash
use_gui:=false
```

* 直接读取配置文件
* 启动 Gazebo 仿真

---

## 开发规范
### 1、ROS2 通信：

* 话题（Topic）：
  * 命名规范：`/<层名>/<话题名>`
    * 层主要以发布者的来源区分，包括以下三层：
    * `sim`：Gazebo 方（主要为 Gazebo Plugin ）
    * `algo`：算法模块
    * `core`：仿真核心的 ROS 包（hps_core）

## 📁 目录结构

```text
HPS_ws/
├── src/
│   ├── hps_bringup/
│   ├── hps_core/
│   ├── hps_description/
│   ├── hps_gazebo/
│   ├── hps_rqt/
│   └── hps_msgs/
│
├── configs/
│   └── launch.yaml
│
├── scripts/
|   ├── build.sh
|   ├── start.sh
│   └── setup_envs.sh
|
├── README.md
|
├── tools/
|   └── track/
|       ├── track_json_viewer.py
|       └── example.json
|
└── sim.log
```

---

## 🔧 TODO（未来规划）

* [ ] 完善 rqt 配置界面
* [ ] 增加配置校验机制（schema）
* [ ] 支持多配置切换
* [ ] 一键启动脚本（封装 source + launch）
* [ ] 仿真状态监控 UI
* [ ] 日志与数据记录系统

---

## 📌 Notes

* 配置文件不建议直接修改 `install/share` 内容
* GUI 修改应作用于用户配置目录
* 系统默认仅需首次编译一次

---

## 🏁 Summary

HPS 的核心设计思想是：

> **将仿真系统、算法模块与配置管理解耦，并通过 ROS 2 统一连接。**

---
