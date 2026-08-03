# HRT Perception Sim (HPS)

## 📌 概述

**HRT Perception Sim (HPS)** 是一个基于 Gazebo Fortress 的仿真系统，通过 ros_gz 实现与 ROS 2 的联动，主要用于 HRT 无人系统组算法的仿真验证与系统集成测试。

系统目标：

* 提供稳定的仿真运行环境
* 解耦仿真系统与算法模块
* 支持可视化配置（rqt）
* 支持快速启动与批量实验

---

## 🚀 部署（从零搭建）

> 目标平台：**Ubuntu 22.04 + ROS 2 Humble + Python 3.10**（系统自带）。
> 运行 rqt 配置窗与 Gazebo 需要图形桌面环境。

### 1. 安装 ROS 2 Humble

按 [ROS 2 Humble 官方安装指引](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html) 完成安装（推荐 `ros-humble-desktop`，自带 rqt/PyQt5 等 GUI 依赖），并确保 `ros2` 命令可用。

### 2. 安装系统依赖

```bash
# Gazebo Fortress（仿真引擎）
sudo apt-get install ignition-fortress

# ros_gz：ROS 2 与 Gazebo 的桥接
sudo apt install ros-humble-ros-gz

# C++ YAML / JSON 解析（节点与配置读取）
sudo apt install libyaml-cpp-dev nlohmann-json3-dev

# Python 依赖（配置解析、依赖拉取）
sudo apt install python3-yaml python3-vcstool
```

> UI 主题（BreezeStyleSheets）已编译资源 **vendor 进仓库**，运行时**无需任何 pip 依赖**。

### 3. 获取代码与依赖包

```bash
# 克隆 HPS 主仓库（地址按实际内网仓库填写；目录名以克隆结果为准）
git clone <HPS 仓库地址>
cd <克隆得到的仓库目录>          # 后续命令都在仓库根目录执行

# 拉取依赖包（autoware_msgs / ins_msgs 等，走内网 ssh，需有权限与 ssh key）
# 若报错 "can't open ... dependency.repos"，说明当前不在仓库根目录
vcs import src --input dependency.repos
```

依赖包位于 `src/` 下（`autoware_msgs`、`ins_msgs`、`lidar_msgs`、`can_msgs`、`jsk_recognition`、`hpl`、`pathplanninga` 等），开发时视为只读参考。

### 4. 首次构建

```bash
chmod +x scripts/setup.sh
source scripts/setup.sh      # 设置环境变量并注册 hps 命令

# 首次构建：依赖包与 hps 包全部构建（依赖包只需这一次）
colcon build --symlink-install
```

之后对 hps 自身增量构建统一用 `hps build`（见下），会自动再生 rqt UI 代码并校验赛道文件。

### 5. 运行

```bash
hps run                 # 带启动配置 GUI（rqt）
hps run --gui false     # 跳过 GUI，直接读 .config/launch.yaml 启动
```

首次打开在"启动配置"页，之后会记住你上次停留的页面（tab 与工具箱页）。配置完成点"启动仿真"，随后 Gazebo 窗口出现、可在"运行控制"页操控车辆。

---

## 📦 依赖一览

### 🐢 ROS2 软件包（`dependency.repos` 管理，置于 `src/`）：

* ins_msgs
* lidar_msgs
* autoware_msgs
* jsk_recognition（jsk_footstep_msgs / jsk_recognition_msgs / jsk_rviz_plugins_w）
* hpl / pathplanninga

### 📚 系统库（apt）：

* Gazebo Fortress（`ignition-fortress`）
* ros_gz（`ros-humble-ros-gz`）
* yaml-cpp（`libyaml-cpp-dev`）
* nlohmann/json（`nlohmann-json3-dev`）
* Python：`python3-yaml`、`python3-vcstool`；rqt / PyQt5 随 `ros-humble-desktop` 安装

> UI 主题资源（BreezeStyleSheets，MIT + Material 图标 Apache）已 vendor 在 `hps_rqt_launch/vendor/`，无 pip 运行时依赖。

---

## 🛠️ 构建

`hps build` 依次执行：

1. **再生 rqt UI 代码**（`resource/*.ui` → `ui/*_ui.py`，`hps_rqt_launch`）
2. **校验赛道文件**（`validate_tracks.py`，schema + 语义，仅全量构建时）
3. **colcon build** 构建 8 个 hps 包

只构建部分包（跳过赛道校验）：

```bash
hps build hps_rqt_launch          # 单包
hps build hps_core hps_rqt_launch # 多包
```

---

## 🚀 使用

### 命令 `hps`

#### 1. `hps run` / `hps`
启动仿真系统，`hps` 即 `hps run`。

参数：
* `--gui`：是否使用可视化界面配置，默认 `true`。
  * `true`：打开 rqt 配置窗，改配置 → 启动仿真（也可手动改 `.config/launch.yaml`）。
  * `false`：跳过 GUI，直接读 `.config/launch.yaml` 启动。

#### 2. `hps build`
构建仿真系统（见上），可加包名只构建部分包。

#### 3. `hps clean`
清理 `build/`、`install/` 中的仿真相关产物与 `log/`。

#### 4. `hps help`
查看所有可用命令。

### 配置项

* **启动配置**：`${HPS_CONFIG_DIR}/launch.yaml`（默认 `.config/launch.yaml`），通过 rqt 或手动编辑。
* **话题配置**：rqt"启动配置"页的 ROS2 话题列表，每行 = 启用开关 | 话题名 | 频率 | **配置**按钮。
  * 4 个列表行：`/sense_cone_bbox`、`/INSOutput`、`/current_pose`、`/lidar_output`（可改话题名与频率）。
  * 2 个独立开关：`/ECU_msg`（自动 res_go）、`/core/global_map`（发布全局地图）。
  * 统一按频率定时发布（**无发布模式**）；点击"配置"会用系统默认编辑器打开对应节点的 YAML（`hps_core/config/*.yaml`），深度参数在那里调整。

### 主题

UI 主题为 BreezeStyleSheets（默认 `dark-blue`），用环境变量切换：

```bash
HPS_THEME=light hps run        # 浅色
HPS_THEME=dark-cyan hps run    # 深色青
```

可用变体：`dark`、`light`、`dark-blue`、`dark-cyan`、`dark-green`、`dark-pink`、`dark-purple`、`dark-red` 及对应 `light-*`，另有 `-alt` 变体。

---

## 🚪 关闭

优先点击 rqt 底部"停止仿真"按钮（SIGINT → 逐级升级优雅关闭）；或关闭 Gazebo 与 rqt 窗口。若从终端 `Ctrl+C`，建议先看 [启动链路指南](docs/guides/launch-chain.md) 的关闭一节。

### 🌐 环境变量说明

| 环境变量        | 说明             |
| --------- | -------------- |
| `HPS_WS_PATH` | HPS 工作空间路径，默认为当前工作空间绝对路径 |
| `HPS_CONFIG_DIR` | HPS 配置文件路径，默认为 `${HPS_WS_PATH}/.config` |
| `XDG_CONFIG_HOME` | XDG 配置目录，默认为 `${HPS_CONFIG_DIR}/xdg_config_home`，用于隔离 rqt 等配置 |
| `HPS_LOG_DIR` | HPS 日志文件目录，默认为 `${HPS_WS_PATH}/.sim_log` |
| `HPS_THEME` | UI 主题变体（BreezeStyleSheets），默认 `dark-blue` |
| `RCUTILS_CONSOLE_OUTPUT_FORMAT` | ROS 2 控制台日志格式，默认为 `[{severity}] [{name}]: {message}`。注意：若手动覆盖该变量，请使用**单引号**赋值避免 bash 展开问题（`export RCUTILS_CONSOLE_OUTPUT_FORMAT='[{severity}] [{name}]: {message}'`） |
| `RCUTILS_COLORIZED_OUTPUT` | ROS 2 日志颜色分级，默认为 `1`（WARN 黄/ERROR 红。若 tee 终端日志可用 `less -R` 查看） |
