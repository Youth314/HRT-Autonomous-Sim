# track.json `path` 曲线规格（跨语言硬契约）

本文档是赛道中线曲线的**权威数学规格**，C++（TrackProvider，权威实现）、
TS（track-editor 预览）、Python（validate_tracks 校验）三端必须一致遵守，
并以 `testdata/path_golden.json` 黄金测试向量互相锁定。

配套设计文档：`.agents/docs/design/centerline-pipeline-plan.md`。
规格源自 track-editor 既有实现（`src/domain/segments.ts`），调研日期 2026-07-26。

## 1. 数据结构

```jsonc
"path": {
  "points":   { "<point_id>": { "x": 0.0, "y": 0.0, "z": 0.0 } },  // z 可选，缺省视为 0
  "segments": { "<segment_id>": { "type": "line|arc|bezier", "point_ids": ["p1", "p2", ...] } },
  "order":    ["seg1", "seg2", ...]   // 段的行驶方向顺序，至少 1 段，不得重复引用
}
```

- 段的**起点** = `point_ids` 首元素，**终点** = `point_ids` 末元素；
- **链式连续**：`order` 中相邻两段必须共享端点 id（前段终点 id == 后段起点 id）；
- **闭环为结构性推导**：末段终点 id == 首段起点 id 即闭环。
  **禁止存储 `closed` 字段**（editor 校验器对其报错）；
- `order` 段序 = 行驶方向；曲线起点应与 `start_pose` 位置/朝向对齐（校验器检查）。

## 2. 段类型数学定义

### line（2 个点）

起点到终点的直线段；参数 t∈[0,1] 线性插值（x、y、z 同）。

### arc（3 个点：起、中、终）

- 圆为三点**外接圆**（circumcircle），行列式法：
  `d = 2·(ax·(by−cy) + bx·(cy−ay) + cx·(ay−by))`，|d| < 1e-9 视为共线；
  圆心 x = (|a|²(by−cy) + |b|²(cy−ay) + |c|²(ay−by)) / d，y 对称；
- **共线退化**：按起点→终点直线处理，并产生 `arc-collinear` 警告；
- **扫掠方向**：从起点角到终点角存在两条弧，取**经过中点**的一条——
  设逆时针扫掠角 ccw = positiveDelta(startAngle, endAngle)∈[0, 2π)，
  若 positiveDelta(startAngle, midAngle) ≤ ccw（+ε）则 sweep = ccw（逆时针），
  否则 sweep = −(2π − ccw)（顺时针）；
- 参数 t∈[0,1]：angle = startAngle + sweep·t，点 = 圆心 + r·(cos, sin)；
- **z 插值**：起点 z 到终点 z 按 t 线性插值（**中点的 z 被忽略**）。

### bezier（n ≥ 2 个控制点，阶数 n−1）

De Casteljau 递归插值，x、y、z 三维同权参与
（任一控制点 z 缺失时全段 z 视为缺失，按 0 处理）。

## 3. 等弧长采样算法（权威流程）

输入：`path` + 采样间隔 `spacing`（米）。输出：`{x, y, z, yaw, s}` 点列 + `closed` 标志。

1. **打平**：按 `order` 逐段求值——line 取端点两点即可（精确）；
   arc / bezier 以 **N = 64** 等分参数 t 求值（含端点，65 个点）。
   拼接时去除相邻段重复的共享端点；
2. **弧长表**：对打平折线累计欧氏距离（含 z），得每个顶点的累计弧长，总长 L；
3. **等距行走**：s = 0, spacing, 2·spacing, … 在折线上线性插值取点；
   - 开环：末尾必补 s = L 的终点（即使与上一采样点间距不足 spacing）；
   - 闭环：不重复输出起点（最后一个采样点与起点的间距 ∈ (0, spacing]）；
4. **yaw**：取该点所在打平折线段的切向 `atan2(Δy, Δx)`（闭环时末点切向回绕到首段）；
5. 输出附带每点累计弧长 `s` 与整体 `closed` 标志。

> 打平密度 N=64 是权威参数（黄金向量按此生成）；editor 预览用 32 等分，
> 属非权威实现允许的偏差。

## 4. 平滑性契约

- 拼接点 **G1（切线连续）为硬性要求**，由 editor 的 smooth 约束保证、
  校验器以相邻采样点 yaw 差分检查兜底（阈值见校验器配置）；
- G2（曲率连续）暂不要求。

## 5. 黄金测试向量

`testdata/path_golden.json`：每条用例含 `path` 输入、`spacing`、期望采样输出。
三端测试必须以容差 **1e-6 m / 1e-6 rad** 复现（Python 参考实现：
`src/tools/track/path_sampler.py`，用于生成与校验；C++ 为运行时权威；TS 为预览）。

## 6. 遗留字段

`mid_points`：旧的离散中线格式，仅作无 `path` 赛道的降级数据源（如 figure8），
新赛道不再写入，长期退役。
