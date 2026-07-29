# HRT Perception Sim (HPS)

## 📌 概述

**HRT Perception Sim (HPS)** 是一个基于 Gazebo Fortress 的仿真系统，通过 ros_gz 实现与 ROS 2 的联动，主要用于 HRT 无人系统组算法的仿真验证与系统集成测试。

系统目标：

* 提供稳定的仿真运行环境
* 解耦仿真系统与算法模块
* 支持可视化配置（rqt）
* 支持快速启动与批量实验

---

## 📦 依赖

### 🐢 ROS2 软件包：

* ins_msgs
* lidar_msgs
* autoware_msgs
* jsk_recognition
  * jsk_footstep_msgs
  * jsk_recognition_msgs
  * jsk_rviz_plugins_w

### 📚 其他第三方库：

* Gazebo Fortress
```bash
sudo apt-get install ignition-fortress
```

* ros_gz：ROS 2 Humble 版本的 ros_gz 包，安装命令如下：
```bash
 sudo apt install ros-humble-ros-gz
```

* yaml-cpp：用于解析 YAML 配置文件，安装命令如下：
```bash
 sudo apt install libyaml-cpp-dev
```

* nlohmann/json：用于处理 JSON 数据，安装命令如下：
```bash
 sudo apt install nlohmann-json3-dev
```


## 🛠️ 构建

首先需要 source setup 文件（需要先给予脚本执行权限，下同）：
```bash
source scripts/setup.sh
```

使用命令行构建：
```bash
hps build
```

## 🚀 使用

使用命令行运行：
```bash
hps run
```

### 关于命令 `hps` ：
#### 1. hps run 和 hps
用于启动仿真系统，`hps` 即 `hps run` 。

参数说明：
* `--gui`：是否使用可视化界面进行配置，默认为 `True`。
  
  * 说明：可以手动修改 `configs/launch.yaml` 中的参数来控制仿真行为，或者通过 rqt 界面进行修改（use_gui:=true）。当 use_gui 设置为 false 时，仿真将直接读取配置文件并启动。

#### 2. hps build
用于构建仿真系统，执行后会自动进行 colcon build 及项目构建。

#### 3. hps clean
用于清理构建文件，执行后删除 build/、install/ 中的仿真相关文件，并删除 log/ 目录。

#### 4. hps help
用于查看命令行工具的帮助信息，执行后会显示所有可用命令。

## 🚪 关闭
只需确保关闭以下窗口：
* Gazebo 窗口
* rqt 窗口（如果使用了 GUI 配置）

### 🌐 环境变量说明（不建议更改）

| 环境变量        | 说明             |
| --------- | -------------- |
| `HPS_WS_PATH` | HPS 工作空间路径，默认为当前工作空间绝对路径 |
| `HPS_CONFIG_DIR` | HPS 配置文件路径，默认为 `${HPS_WS_PATH}/.config` |
| `XDG_CONFIG_HOME` | XDG 配置目录，默认为 `${HPS_CONFIG_DIR}/xdg_config_home`，用于隔离 rqt 等配置 |
| `HPS_LOG_DIR` | HPS 日志文件目录，默认为 `${HPS_WS_PATH}/.sim_log` |
| `RCUTILS_CONSOLE_OUTPUT_FORMAT` | ROS 2 控制台日志格式，默认为 `[{severity}] [{name}]: {message}`。注意：若手动覆盖该变量，请使用**单引号**赋值避免 bash 展开问题（`export RCUTILS_CONSOLE_OUTPUT_FORMAT='[{severity}] [{name}]: {message}'`） |
| `RCUTILS_COLORIZED_OUTPUT` | ROS 2 日志颜色分级，默认为 `1`（WARN 黄/ERROR 红。若 tee 终端日志可用 `less -R` 查看） |
