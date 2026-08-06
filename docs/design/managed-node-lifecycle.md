# 设计决策：hps_core 节点生命周期与受控关闭

- 状态：已实施（2026-08）
- 相关代码：`hps_core/include/hps_core/common/{ManagedNode,NodeMain}.hpp`；hps_core 全部 14 个节点已迁移至 `common::ManagedNode`；`hps_rqt_launch` 的 Start/Stop 仿真按钮（`hps_rqt_launch_plugin.py`）；`hps_core/launch/hps_core.launch.py`

## 背景与需求

hps_core 的 14 个节点长期是同一套重复骨架（`Node("xxx")` + 逐字相同的 Main、复制的 `NormalizePublishMode`、复制的 yaml 加载），缺少任何"受控关闭"手段——节点只依赖 rclcpp 的默认信号行为。需求有两点：

1. 收敛同质化：给节点创建提供统一工具类。
2. 可控、方便的关闭方式：既能在运行期（GUI / 脚本）优雅停止，又不破坏现有 launch / 桥接 / GUI 生态。

## 备选方案

### 生命周期实现

- **rclcpp_lifecycle 托管节点**：标准 ManagedNode，`ros2 lifecycle` CLI 支持完整状态机。代价是把全部节点的构造逻辑拆成 configure/activate/cleanup 三态并接入 lifecycle 管理器，改动面大，且与现有 launch/桥接的"普通节点"假设不兼容。
- **自写轻量基类（选定）**：`ManagedNode` 提供 `kIdle/kRunning/kStopping/kStopped` 相位状态机 + `OnStart()/OnStop()` 虚钩子，风格对齐项目已有的 `RacecarStateMachine.hpp`，改造成本低。

### 关闭触发方式

- **全局 `/core/shutdown` 话题**：一条消息关闭整个系统，但耦合所有节点、缺少逐个控制能力。
- **每节点 `~/shutdown` 服务（选定）**：`std_srvs/srv/Trigger`，`ros2 service call` 即可单节点关闭；节点自行注册，无需外部登记表。
- **"管理器"节点统一注册所有节点名并逐个调服务**：能支持有序关闭，但需维护节点名单，当前无此需求（见后果）。

### 整树停止手段

- **进程组 SIGINT（选定）**：Launcher 的 Stop 按钮向 `ros2 launch` 子进程组发 SIGINT，launch 优雅关闭并终止所有子进程；各节点经 rclcpp 信号处理统一走 `Stop()` 清理，gz 靠 `on_exit_shutdown:=true` 退出。无需任何额外注册机制。
- **GUI 逐个调 `~/shutdown` 服务**：需要 GUI 硬编码节点名清单，与 launch 配置耦合，且节点不在线时会失败。

## 决定

1. **新增三个 header-only 工具类**（`hps_core/common/`）：
   - `ManagedNode.hpp`：轻量生命周期基类，注册 `~/shutdown` 服务（`std_srvs/srv/Trigger`）；
     同时承担系统配置读取（`LoadPackageYaml` / `DeclarePublishRate` / `DeclareTopicName`，
     可选能力，需要时调用）。原 `NodeConfig.hpp` 的 yaml 加载能力已并入，`PublishMode`
     等过时设计随文件删除。
   - `NodeMain.hpp`：`RunNode<T>()` 统一入口（init → 构造 → Start → spin → Stop → shutdown）。
2. **`~/shutdown` 服务回调语义**：先 `Stop()`（相位推进并执行 `OnStop()`），再由分离线程延迟 50ms 调 `rclcpp::shutdown()`——不在回调内直接 shutdown，规避单线程 executor 下服务响应无法送达/死锁的问题。
3. **整树关闭走进程组 SIGINT**：Launcher「停止仿真」按钮与插件关闭都发 SIGINT；终端 Ctrl+C 同理。
4. **移除 hps_core.launch.py 中 hps_rqt_control 的自动启动**：运行控制面板并入 Launcher（`control_panel.py`），避免 GUI 模式出现双面板。`hps_rqt_control` 包保留，供无 GUI 模式手动使用。

## 后果

- **SIGINT 与 `~/shutdown` 服务收敛于同一 `Stop()` 路径**：rclcpp 默认 `SignalHandlerOptions::All`，SIGINT/SIGTERM 都触发 `rclcpp::shutdown()` → spin 返回 → `Stop()`。因此"整树停止"用 SIGINT 就已优雅，**不需要管理器**；`~/shutdown` 服务的价值在单节点关闭、headless/CI 脚本化控制、开发期单独重启某节点。
- **收益**：14 个 Main 文件从逐字重复缩为一行；Ctrl+C / Stop 按钮都能可靠触发 `OnStop()` 清理；新增节点的样板代码大幅减少。
- **代价**：节点类不再直接继承 `rclcpp::Node`（继承 `ManagedNode`），对老代码是行为透明的；迁移节点时 CMakeLists 需补 `std_srvs` 依赖；`hps run --gui false` 模式失去内嵌控制面板（用键盘/回放工具或手动启动 rqt_control 替代）。
- **已知边界**：`~/shutdown` 服务仅在节点存活时可调；进程组 SIGINT 不保证子进程间关闭顺序（当前无顺序要求）。

## 后续演进（当前未做）

- **有序关闭**：若出现"必须先停控制命令、再停感知、再停 gz"的硬性顺序需求，再加一个 coordinator 节点登记受管节点并逐个调 `~/shutdown`。
- ~~**`NodeConfig` 下沉**~~（已完成，2026-08）：`publish_rate/publish_mode` 与 yaml 加载的重复代码已并入 `ManagedNode`，各节点改经 `LoadPackageYaml` / `DeclarePublishRate` / `DeclareTopicName` 读取。
