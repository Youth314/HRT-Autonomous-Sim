# 设计与实施计划：赛道中线流水线（path → TrackProvider 采样 → 消费者）

- 状态：**评审中（待确认后实施）**
- 前置：[TrackProvider 设计与实施计划](track-provider-plan.md)（已完成，含 YAML 中间层移除）
- 关联缺口：[新老仿真对比](legacy-sim-comparison.md) §4（完赛判定、圈速计时两代皆无）

## 1. 背景与现状

- track-editor 已有完整的 **`path` 体系**（`points` + `segments`(line/arc/bezier) + `order`），
  带顺序语义与 De Casteljau 采样渲染——"连续线"表示已存在；
- 现存 `mid_points`：fsd 系列为左右锥桶配对自动取中点的产物，**经可视化确认不可用**；
  fsd 赛道的 `path` 均为两点一线的占位 stub——两层目前互不关联，且都不可作为权威数据；
- 隐患：`has_core/schemas/track.schema.json` 为 `additionalProperties: false` 且无 `path`
  定义——当前 14 条赛道在安装 jsonschema 后会**全部校验失败**（现在能过只因走了内置降级检查）；
- 中线的目标消费者：进度/完赛判定（COMPLETE 事件源）、圈速统计、`final_waypoints_pub`
  的发布原料、可视化。

## 2. 核心设计：文件只存线，采样在 TrackProvider（2026-07-26 评审修订）

> 修订记录：初版设计为"editor 导出时烘焙 mid_points"（消费存点），评审中改为
> 采样下沉到 TrackProvider——文件不存任何派生数据，与"移除 YAML 中间层"同一哲学，
> 派生漂移问题从根上不存在；采样参数随之上移到各消费者。

| 层 | 载体 | 形态 | 角色 |
|---|---|---|---|
| 存储 | track.json 的 `path` | 稀疏控制点 + line/arc/bezier 段 + `order` + `closed` | **唯一权威源**，只在 editor 中人工调整（可由工具生成草稿起步） |
| 运行时 | `TrackProvider::SampleCenterLine(spacing, Frame)` | 按需等弧长采样（附 yaw、弧长 s、closed） | 各消费者以**自己的 spacing** 现场采样，间隔放各自系统配置 |

- 文件零派生数据 → 无漂移问题、无一致性校验负担；
- 采样实现共三份，权威唯一：**C++（TrackProvider）为权威**；TS（editor 预览）与
  Python（validate_tracks 的平滑性检查）为非权威复刻，三端以一组**黄金测试向量**
  （固定 path → 期望采样结果）互相锁定；
- 曲线规格因此升格为**跨语言硬契约**（见 §3），必须在 schema 中定义到无歧义；
- `mid_points` 字段降级为**遗留兼容**：TrackProvider 优先消费 `path`，
  无 path 时退回 mid_points（figure8 等存量赛道的过渡通道），长期退役。

## 3. 数据契约（写入 schema description 与校验器）

1. `path.order` 的段序 = **行驶方向**；曲线起点 ≈ start_pose（校验器检查位置与朝向对齐）；
2. 闭环由 `path` 层显式 `closed` 标志声明，采样结果附带该标志（开环如 acceleration 为 false）；
3. **曲线规格为跨语言硬契约**（C++/TS/Python 三端照此实现）：
   段类型 line / arc / bezier 的精确数学定义（bezier 按 De Casteljau、支持任意阶；
   arc 的表示方式**待调研 editor 现状后定死**）、`order` 遍历规则、段间共享端点语义；
4. 采样输出元素附带 `{x, y, z, yaw, s}`（yaw 沿切向，s 为累计弧长）——未来逐点扩展
   （如 `speed` 目标速度，editor"刷速度"）为可选字段，无破坏性变更；
5. 中线缺失是**合法的显式状态**（校验器警告而非错误）：仿真照常运行，
   进度/完赛/waypoints 等消费者优雅降级为不可用；
6. 遗留 `mid_points`（如 figure8）：仅作无 path 时的降级数据源，新赛道不再写入。

## 4. 分期实施

- [x] **第 1 期：曲线规格定死 + schema 统一 + 数据大扫除** ✅ 2026-07-26
  - **调研并定死曲线规格**：editor 的 arc = 三点外接圆（共线退化直线）、bezier 任意阶
    De Casteljau、arc 的 z 为起终点线性插值（中点 z 忽略）——规格落档
    `has_core/schemas/track_path_spec.md`；黄金测试向量 `schemas/testdata/path_golden.json`
    （4 用例，经解析解核验；打平密度 N=64 为权威参数）
  - **重要修订**：闭环为**结构性推导**（末段终点 id == 首段起点 id），禁止存储 `closed`
    字段——这本就是 editor 校验器的既定规则，计划初稿的"显式 closed 标志"作废
  - `path` 定义并入 `has_core/schemas/track.schema.json`（path 设为必需、mid_points 标记
    deprecated、补 end_point）；适配脚本 `generate:project-config` 增加 schema/规格/
    黄金向量的单向拷贝同步，editor 副本已对齐
  - `validate_tracks.py`：path 结构校验（段类型/点数/id 解析/order 连通性/closed 禁存）、
    stub-path（总长 <10 m 且锥桶 >10）与遗留 mid_points 降级为警告；
    新增 `path_sampler.py`（Python 参考采样实现，黄金向量生成器）
  - 删除 fsd 1–9 的自动生成 mid_points（共 700 点；figure8/example 暂留并有警告提示）
  - editor 独立性审计通过：src/ 无跨工作区引用（唯一关联收敛在适配脚本）
- [x] **第 2 期：TrackProvider 曲线采样（权威实现）** ✅ 2026-07-26
  - 零依赖曲线求值落地 `common/PathSampler.hpp`：line / arc / De Casteljau（任意阶）+
    N=64 打平 + 等弧长行走；`TrackProvider::ParsePathSpec` 解析 path（id→下标、
    连通性校验、闭环结构推导，违规即 Load 失败）
  - `SampleCenterLine(spacing, Frame)` → `{x, y, z, yaw, s}` + closed；path 为 stub
    （总长 <10 m）且有遗留 mid_points 时降级采样其折线（闭环启发式：首末距 <3×平均点距）
  - **gtest 落地**（项目首批单元测试）：黄金向量回放（1e-6 容差全过）+ 共线 arc 退化用例；
    14 条真实赛道 path 解析验证通过
- [ ] **第 3 期：editor 中线制作体验（主菜）**
  - 拼接点 smooth/corner 属性与 G1 切线联动（见 §6 平滑性契约）
  - **草稿生成器**：L/R 锥桶配对中点 → Catmull-Rom → 闭式转 bezier 链（天然 G1）——
    自动生成只当起点，成品靠可视化人工调（editor 存在的意义）
  - 编辑体验：中线图层开关、行驶方向箭头、起点对齐提示、采样预览（TS 复刻采样，对齐黄金向量）
  - validate_tracks 平滑性检查（Python 复刻采样做 yaw 连续性校验）
- [ ] **第 4 期：赛道中线重制（人工，工具就绪后进行）**
  - 在 editor 中逐条重做各赛道 path（acceleration 系列为平凡直线；fsd 系列工作量最大）
  - 完成的赛道可在校验器中升级为"中线契约硬性检查"
- [ ] **第 5 期：消费端落地**
  - `ProgressTrackerNode`（新）：进度/圈数/冲线 → COMPLETE 事件（补状态机缺口）
    + `/core/lap_stats`（has_msgs 首条真实消息，纯 ROS 域）；采样 spacing 取自其系统配置
  - `final_waypoints_pub` 改造：以 `SampleCenterLine` 为发布原料，按顺序逐步发布，
    waypoint 间隔放 `planning_simulator/final_waypoints_pub` 侧系统配置
    （**前置调研**：其现有数据源与消息装配逻辑，动工前补充）
  - 可视化：GlobalMapMarker 中线 LINE_STRIP + 方向箭头；rqt 缩略图叠加中线

## 5. 决策记录（2026-07-26 评审已定）

| # | 决策 | 结论 |
|---|---|---|
| 1 | 现存自动生成 mid_points | **删除**（fsd 系列；不可用数据留着只会被误消费，git 历史可找回） |
| 2 | 单一 schema 来源 | **`has_core/schemas/`**（运行时是最终消费者），editor 引用/同步 |
| 3 | 采样位置与 spacing | **采样在 TrackProvider 运行时进行**（评审修订，推翻初版"editor 烘焙"方案）：文件只存线，`SampleCenterLine(spacing, Frame)` 按需采样，spacing 上移为各消费者的系统配置项——无派生数据、任意密度、参数归消费者 |
| 4 | figure8 的 30 个 mid_points | **暂不动**，后续单独确认 |
| 5 | 逐点速度字段 | 指 `autoware_msgs/Lane` 中 waypoint 的目标速度（`twist.twist.linear.x`），弯道限速的原料；**暂不进 schema**，`mid_points` 元素保持对象形态为将来可选 `speed` 字段留位 |

## 6. 曲线与平滑性契约（2026-07-26 评审补充）

"spline 还是 bezier"是伪对立——首尾相接的三次 bezier 链即分段样条（SVG/矢量编辑器模型）。
实质问题是**接头连续性等级**，约定如下：

- **G1（切线连续）为硬性要求**：接头两侧切线方向一致，消灭折角，保证采样点 yaw 连续；
  G2（曲率连续）暂不强求（对速度剖面有意义，仿真真值线非必需）；
- **保留 line/arc/bezier 分段模型**：直线段是真实资产（acceleration、大直道），
  纯样条穿点画不出精确直线；
- editor 拼接点引入 **smooth / corner** 属性：smooth 点强制两侧切线共线
  （bezier 控制柄与相邻段末端切向联动），corner 点显式允许折角；
- **草稿生成**：Catmull-Rom 穿过 L/R 配对中点 → 闭式转换为三次 bezier 链
  （天然 G1，人工在此基础上微调）；
- **校验兜底**：validate_tracks 对采样点列做相邻 yaw 差分检查，
  接头跳变超阈值即警告——独立于 editor 实现的客观平滑性检查。

三道防线：生成平滑（CR 草稿）→ 编辑保平滑（smooth 约束）→ 校验验平滑（yaw 连续性）。

## 7. track-editor 独立性约束（2026-07-26 评审补充）

editor 的定位是**实现 track.json 格式规格的独立可视化工具**，不是 HAS 项目的组件
（类比：SVG 编辑器实现 SVG 规格）。与本项目的全部关联收敛在可再生成的适配层：

- editor 无 ROS 依赖、不进 colcon 构建、保存靠浏览器下载（从不直接写工作区）——维持现状；
- **schema 与黄金测试向量的唯一源在 `has_core/schemas/`**，editor 经
  `generate:project-config` 单向拷贝获取；editor 源码**禁止**直接引用工作区路径
  （如 `import '../../../src/has/...'`）；
- editor 的一切功能（编辑、草稿生成、采样预览）只操作 track.json 自身内容，
  不引入任何仿真/项目语义。

## 8. 验收标准

- 安装 jsonschema 后 `has build` 全绿（schema 隐患修复）
- 三端采样实现（C++ 权威 / TS 预览 / Python 校验）对黄金测试向量输出一致（容差内）
- TrackProvider 曲线采样有 gtest 覆盖（项目首批单元测试）
- 至少一条重制完成的赛道跑通：进度→冲线→COMPLETE→圈速统计→final_waypoints 发布全链路
- track.json 中不含任何派生数据（新赛道无 mid_points）
- editor 源码中 grep 不到指向工作区的相对路径引用（独立性约束 §7）
