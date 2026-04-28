# HRT Perception Sim (HPS)

*本文档为 HRT Perception Sim (HPS) 的开发文档*

## 📌 概述

具体的构建和使用说明请参考 [README-USE.md](README-USE.md)，本文件主要面向开发者，包含系统架构、开发规范、目录结构等内容。

## 🧱 系统架构

### 📁 目录结构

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
├── .configs/
|   ├── xdg_config_home/
│   └── launch.yaml
│
├── scripts/
|   ├── common.sh
|   ├── hps.sh
│   ├── setup.sh
│   └── tasks/
│       ├── build.sh
│       ├── clean.sh
│       └── run.sh
|
├── README-DEV.md
|
├── README-USE.md
|
├── requirements.txt
|
├── tools/
|   └── track/
|       ├── track_json_viewer.py
|       └── example.json
|
└── .sim_log/
    └── debug_snapshot/
```

**根据以上目录结构，项目主要分为以下几个部分：**

* `src/`：包含所有 ROS2 软件包的源代码，每个包负责不同的功能模块。 

* `.config/`：存放用户配置文件，仿真启动时会读取这些配置来控制仿真行为。

* `scripts/`：包含构建和运行等脚本，简化开发和使用流程。

* `tools/`：包含一些开发时使用的辅助工具，如赛道 JSON 可视化工具。

* `README.md`：项目文档，包含系统架构、开发规范、目录结构等内容。

* `.sim_log`：存放仿真日志文件，记录仿真过程中的重要事件和调试信息。

**接下来是对其中一些部分的进一步说明：**

* `src/`：
  * `hps_bringup`：启动包，包含总 launch 文件和启动配置文件，用于启动整个仿真系统。

  * `hps_core`：核心 ROS2 包，包含与 Gazebo 无关的核心逻辑，如算法与仿真间的 ROS2 通信接口，车辆状态机等。
  
  * `hps_description`：Gazebo 的静态资源包，主要包含 model，mesh 等资源文件。

  * `hps_gazebo`：Gazebo 插件包，包含所有 Gazebo 插件和世界文件。

  * `hps_rqt`：rqt 插件包，提供可视化界面用于配置、监控和操作仿真状态。

  * `hps_msgs`：自定义 ROS 消息包，用于仿真内部通信。

* `.config/`：目前仅包含 `launch.yaml`，后续考虑添加通过 rqt GUI 来管理和修改多个配置文件的功能。

* `scripts/`：
  * `setup.sh`：用于设置开发环境变量，并在 shell 中注册 `hps` 命令。
  * `hps.sh`：统一命令分发入口，负责解析 `hps build / clean / run`。
  * `common.sh`：公共 shell 函数与环境初始化逻辑。
  * `tasks/build.sh`：执行赛道 YAML 生成与 colcon build。
  * `tasks/clean.sh`：清理 build/install/log 等构建产物。
  * `tasks/run.sh`：执行仿真启动命令。


## 开发规范

### 1、ROS2 和 Gazebo 通信：

* **话题名称**：
  
  命名格式：`/<层名>/<话题名>`，其中层主要以发布者的来源区分，包括以下三种：
    * `sim`：Gazebo 包（主要为 Gazebo Plugin ）
    * `algo`：算法模块
    * `core`：仿真核心的 ROS 包（hps_core）

  例如：`/sim/racecar_state`

  如果话题是需要与 Gazebo 进行桥接的，建议统一 Gazebo 和 ROS2 中的话题名，并通过层名进行区分，然后在 `hps_core/config/ros_gz_bridge.yaml` 中进行桥接配置。

  例如：Gazebo 中的话题名为 `/sim/racecar_state`，ROS2 中的话题名为 `/core/racecar_state`。

* **消息格式**：

  尽量使用 ROS2 标准消息类型和 `autoware_msgs` 中的消息类型。
  
  涉及到与 Gazebo 进行桥接通信的部分，尽量使用 ros_gz_bridge 支持的桥接消息格式（位于 `ros_gz_bridge/mappings.py`）。

### 2、配置使用：

配置文件主要分为两类：

* **用户配置**：默认在 `.config/` 目录下的 YAML 文件。

  配置文件的目录可以通过修改环境变量 `HPS_CONFIG_DIR` 来指定。仿真启动时会读取这些配置来控制仿真行为。用户可以通过 **手动** 或 **rqt GUI** 来在启动前修改这些配置。

* **系统配置**：位于 `src/` 中的各种配置文件。
  
  这些文件会在编译后被安装到 `install/` 目录下，并通过 ROS2 自带的 Find Package Share 机制进行读取。因此这些配置 **不允许在运行时进行任何修改** ，它们应当是运行时只读的。

新增的配置要严格按照上述两种的分类进行管理。

### 3、命名规范

* **文件命名**：
  * C++ 文件：使用大写字母开头的驼峰命名法，例如 `CurrentPosePubNode.cpp`。
  * Python 文件：使用小写字母和下划线分隔，例如 `track_json_viewer.py`。
  
  * 特殊文件：
    * Gazebo 插件：以 `Plugin` 结尾，例如 `RacecarPlugin.cpp`。
    * ROS2 节点：以 `Node` 结尾，例如 `CurrentPosePubNode.cpp`。
    * 主函数（main）文件：以 `Main` 结尾，例如 `CurrentPosePubNodeMain.cpp`。
    * 配置文件：使用小写字母和下划线分隔，例如 `launch.yaml`。
  
  * 后缀：
    * C++ 头文件（不带实现）：`.h`
    * C++ 头文件（带实现）：`.hpp`
    * C++ 源文件：`.cpp`
    * launch 文件：`.launch.py`

* **函数命名**
  * C++ 函数：使用大写字母开头的驼峰命名法，例如 `PublishCurrentPose()`。
  * Python 函数：使用小写字母和下划线分隔，例如 `publish_current_pose()`。

* **变量命名**
  * C++ 变量：使用小写字母和下划线分隔，例如 `current_pose_pub`，类成员变量建议最后加上下划线，例如 `current_pose_pub_`。
  * Python 变量：使用小写字母和下划线分隔，例如 `current_pose_pub`。

## 其他建议

建议从 GitHub 上查阅官方 Gazebo 与 ROS2 集成开发包 ros_gz 的最新版本（注意切换到 Humble 分支）并依据其进行设计开发。

编辑器可以使用 Clangd，并指定其读取 ROS2 的编译配置文件 `compile_commands.json` 来获得更好的代码提示和错误检查，尤其是头文件查找的问题。

## 开发计划
* **算法接口完善**：完成所有算法模块的接口，先做建图的，跑通除感知外所有模块的联合仿真。建图需要两个输入接口：INS 和感知的 BoundingBox。之后需要针对各个模块做独立模块测试的接口。

* **轮胎可视化**：添加 joint，让 Gazebo 可以可视化轮胎的转向和旋转状态。

* **规范日志输出**：简化终端日志输出。

* **配置管理**：开发一个基于 rqt 的配置管理界面，允许用户在启动前通过 GUI 新建、删除、修改、选择配置文件。

* **赛道旋转**：实现赛道的旋转功能，以支持不同角度的仿真测试。
