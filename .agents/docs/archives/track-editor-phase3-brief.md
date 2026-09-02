# 工作简报：track-editor 中线编辑（中线流水线第 3 期）

> 本文是 track-editor 第 3 期（中线编辑）的阶段性交接材料——对应工作已完成，移入归档供参考。
> 汇总背景、必读文件、已定决策与工作项。第 3 期完成后本文可归档删除。

## 1. 使命与边界

实现 track-editor 的中线（path）制作体验——中线流水线计划的**第 3 期**
（完整计划见 [centerline-pipeline-plan.md](centerline-pipeline-plan.md) §4）。

**硬性边界（计划 §7 独立性约束）**：
- editor 是"实现 track.json 格式规格的独立工具"，与 HAS 项目的全部关联收敛在
  适配脚本 `scripts/generate-project-config.mjs`；
- editor 源码（`src/`）**禁止**引用工作区路径（如 `../../../src/has/...`）；
- schema / 曲线规格 / 黄金测试向量的唯一源在 `src/has/has_core/schemas/`，
  editor 侧副本（`tools/track-editor/src/schema/`）由适配脚本单向拷贝，**不得手改**；
- editor 不引入任何仿真/ROS 语义，保存仍走浏览器下载。

## 2. 必读文件（按顺序）

| 文件 | 看什么 |
|---|---|
| `.agents/docs/design/centerline-pipeline-plan.md` | 总计划：§2 双层设计、§3 数据契约、§5 决策记录、§6 平滑性契约、第 3 期任务清单 |
| `src/has/has_core/schemas/track_path_spec.md` | **曲线数学规格（跨语言硬契约）**：line/arc/bezier 定义、闭环结构性推导、等弧长采样算法（权威打平密度 N=64） |
| `src/has/has_core/schemas/testdata/path_golden.json` | 黄金测试向量（4 用例，容差 1e-6）；editor 侧同步副本在 `tools/track-editor/src/schema/testdata/` |
| `tools/track-editor/README.md` + `docs/{USAGE,DEVELOPMENT,API}.md` | editor 自身的使用/开发/接口文档 |
| `tools/track-editor/src/domain/segments.ts` | 现有几何实现（外接圆 arc、De Casteljau、SEGMENT_REGISTRY）——规格即源自于此 |
| `tools/track-editor/src/domain/validators.ts` | 现有校验规则（closed 禁存、order 连通性等） |
| `tools/track-editor/src/domain/trackApi.ts` | 领域接口聚合入口（外部/新功能应经它） |
| `src/tools/track/path_sampler.py` | Python 参考采样实现（黄金向量生成器，可交叉验证） |

## 3. 前情提要（已完成并 commit）

- 赛道 YAML 中间层已移除：xacro 直接消费 `.track.json`；
- `path` 已并入 has_core schema 并设为**必需**；`mid_points` 标记 deprecated
  （fsd 1–9 的 700 个废点已删；figure8/example 暂留）；
- fsd 系列赛道的 path 目前是**两点一线的占位 stub**（第 4 期由人工在 editor 重制）；
- 运行时采样已落地：`TrackProvider::SampleCenterLine(spacing, Frame)`（C++ 权威实现，
  gtest 以黄金向量锁定）；editor 的采样只是**预览用非权威复刻**；
- 适配脚本已含 schema/规格/黄金向量同步（`npm run generate:project-config`）。

## 4. 约束第 3 期实现的已定决策

1. **闭环结构性推导**：末段终点 id == 首段起点 id 即闭环，禁存 `closed` 字段
   （editor 校验器已有此规则）；
2. **G1 切线连续为硬性要求**（计划 §6）：拼接点引入 smooth/corner 属性，
   smooth 点强制两侧切线共线（bezier 控制柄与相邻段末端切向联动）；G2 不要求；
3. **采样在运行时（TrackProvider）**，editor 不做导出烘焙；editor 的 TS 采样实现
   按规格（N=64）编写并以黄金向量测试锁定（预览渲染密度可另行取值）；
4. **草稿生成**：L/R 锥桶配对中点 → Catmull-Rom → 闭式转三次 bezier 链（天然 G1），
   自动生成只当起点，成品靠人工可视化调整；锥桶左右侧当前由命名前缀
   `cone_L_`/`cone_R_` 区分；
5. spacing 是消费者参数，与 editor 无关。

## 5. 第 3 期工作项（自计划摘录）

- [ ] 拼接点 smooth/corner 属性与 G1 切线联动
- [ ] 草稿生成器（L/R 配对 → CR → bezier 链）
- [ ] 编辑体验：中线图层开关、行驶方向箭头、起点对齐提示、采样预览
- [ ] TS 采样复刻 + 黄金向量测试（editor 现有测试设施待调研，无则引入 vitest）
- [ ] editor 文档债：USAGE/DEVELOPMENT 补第 1 期以来的变化（schema 同步机制、
  mid_points 废弃、path 必需化）
- [ ]（工作区侧，可顺带）validate_tracks 的平滑性检查（Python 复刻采样做 yaw 连续性校验）

## 6. 验证方式

- editor：`cd tools/track-editor && npm run dev`（先跑 `npm run generate:project-config`）；
- 采样一致性：TS 测试对黄金向量（1e-6）；可用 `python3 src/tools/track/path_sampler.py
  <track.json> <spacing>` 交叉对照；
- 独立性回归：editor `src/` 内 grep 不到指向工作区的相对路径。
