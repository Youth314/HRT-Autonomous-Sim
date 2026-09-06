# 编排层与前后端分离计划

## 背景与动机

迁移期间暴露的问题经代码审查收敛为同一根源：**系统生命周期缺少集中管理与收敛保证**。

- 停止逻辑分散在 rqt 插件（停止/强杀/关窗钩子）、内层 launch（on_exit_shutdown）、
  外层 launch、dev_sim.sh 多处；"停止成功"= 请求成功而非系统收敛。
- GUI 直接参与业务数据链（rqt 持有 `/command` 发布器）、直接编排进程（Popen launch）。
- 偶发"车自走"、残留节点、DDS 僵尸话题记录（/dev/shm FastDDS 段）均属
  "关闭/重启状态不收敛"的表现。
- 无头运行与 GUI 运行走不同入口（脚本拼停止序列 vs rqt 按钮内编排逻辑）。

目标：**单一编排层承担系统生命周期（状态机 + 有序关闭 + 收敛自检）；UI 只做
配置、只读展示与服务调用；无头与 GUI 同一入口**。算法对接的话题/桥接层不变。

## 目标架构

```
┌─ UI（rqt）：配置页 + 按钮→调编排/业务服务 + 只读展示（状态/圈数/用时）
├─ Orchestrator（新增）：
│    系统生命周期状态机 IDLE → STARTING → RUNNING → STOPPING → IDLE
│    start / stop / status / state 服务
│    有序关闭：逐个调节点 ~/shutdown → 停 gz server → 收敛确认 → 兜底强杀
│    收敛自检：停止后校验节点零残留 / 话题无僵尸，异常时告警或清理
├─ 服务层（业务后端）：
│    GO/RESET/EBS 状态控制（服务入口，内部发既有事件契约）
│    手动操控 /command（服务化，不再由 UI 直发）
│    set_pose 位姿修正（服务化，含校验）
│    randomize_start_pose（已有服务，保持）
└─ 消息层（不变）：话题 / ros_gz 桥 / gz——算法对接兼容
```

## 核心设计要点

1. **Orchestrator 形态**：建议 Python（rclpy）节点，属 `has_core` 新增
   `has_orchestrator`，与现有 `has_core.launch.py` 并存过渡。
2. **生命周期状态机**：IDLE 才允许 START；STOPPING 期间拒绝 START/STOP 重入——
   从状态机层面杜绝"重叠窗口"（迁移期"快速重开"问题的根治）。
3. **有序关闭序列**：节点 ~/shutdown（ManagedNode 已有）→ gz `/server_control` →
   轮询确认 launch 树/进程收敛 → 超时升级强杀 → 状态置 IDLE。
4. **残留自检**：stop 完成后校验（node list 为空/无预期外进程、话题发布者无僵尸），
   观测到 FastDDS 僵尸段时给出清理指引（无占用者 `/dev/shm/fastrtps_*` 删除）。
5. **GUI/无头同入口**：rqt 按钮与 headless 脚本都调 `/orchestrator/start`、`/stop`。
6. **UI 降级**：rqt 不再 Popen launch、不再持有 `/command` 发布器；
   状态控制经服务触发既有事件契约（跨桥 String 兼容不破坏）。

## 分阶段计划

| 阶段 | 内容 | 验收（headless 等价性） | 预估 |
|---|---|---|---|
| U0 | Orchestrator **关停接管**：state 服务 + 有序关闭 + 收敛确认 + status；rqt 停止按钮改调它；启动暂不动（launch 照旧） | start（原链路）→ 30s → stop → 断言状态回 IDLE、进程零残留 | 3~5 天 |
| U1 | **启动接管**：/start 服务（先复用 launch spawn）；rqt 启动按钮改调它；无头==GUI 入口统一 | 同一 start/stop 服务链跑通无头与 GUI | 2~3 天 |
| U2 | **命令服务化**：手动操控 /command、set_pose 服务化（后端节点转发）；UI 退出数据链 | 无头脚本完成 go→行驶→重置全流程，UI 仅服务调用 | 2~3 天 |
| U3 | **残留治理**：收敛自检 + 僵尸话题/SHM 清理指引收进 orchestrator；迁移期取证命令固化为其自检功能 | 多次启停循环后环境干净 | 1~2 天 |

每阶段独立提交、独立合 main、以 headless 回归为验收；架构升级全程有迁移基线兜底。

## 待决策项

1. **实现语言**：建议 Python（rclpy）——服务/状态机/进程管理是胶水职责，迭代快；
   非数据路径无需 C++。待确认。
2. **launch 去留**：U0 保留 launch（只接管关闭）；U1 评估后决定是否由 orchestrator
   直接 spawn（倾向最终甩掉——嵌套 launch 的关闭语义正是问题源之一）。待 U1 再定。
3. **服务入口位置**：状态控制（GO/RESET/EBS）是保持"事件话题"并加服务入口，
   还是完全服务化（状态机节点提供服务，事件只作内部契约）。倾向后者，待确认。
4. **与迁移分支的关系**：本计划在迁移合并 main 后启动（新分支）；迁移分支保持
   "纯迁移 + 止血修复"。

## 风险与后果

- **收益**：生命周期收敛（残留/重叠/僵尸整类问题由状态机与自检兜底）；
  无头与 GUI 开发体验统一；UI 崩溃不再影响后端运行；关闭逻辑单一真源。
- **代价**：新增节点与服务契约需要维护；U0 前 rqt 停止路径与 orchestrator
  并存过渡期需保证幂等（双入口调用不冲突）。
- **风险**：行为重构须保持赛事控制链语义（状态机时序、数据契约）不变，
  每阶段以 headless 对照为验收，禁止大爆炸重写。