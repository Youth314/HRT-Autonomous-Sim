# Track Editor 接口文档

## 1. 目的

本文件面向后续的：

- 赛道自动生成算法
- 批处理脚本
- 命令式操作面板
- 未来可能的外部调用方

核心目标是说明：

1. 当前有哪些可直接调用的领域接口
2. 每个接口的输入输出是什么
3. 应该优先调用哪一层，而不是直接碰 UI / reducer

---

## 2. 推荐入口

优先通过：

```ts
import { trackApi } from '../src/domain/trackApi';
```

统一访问以下分组：

- `trackApi.defaults`
- `trackApi.validators`
- `trackApi.operations`
- `trackApi.transforms`
- `trackApi.generators`
- `trackApi.spline`
- `trackApi.segments`

这能避免外部代码依赖内部文件拆分细节。

---

## 3. 核心类型

来自：`src/types/track.ts`

### `TrackData`

```ts
interface TrackData {
  track_name: string;
  start_pose: Pose3D;
  cones: Cone[];
  end_point?: Point3D;
  path: TrackPath;
}
```

---

## 4. Phase 2 路径类型

### `TrackPath`

```ts
interface TrackPath {
  points: Record<string, PathPoint>;
  segments: Record<string, PathSegment>;
  order: string[];
}
```

- `points`：以 id 为 key 的路径点字典
- `segments`：以 id 为 key 的路径段字典
- `order`：段的有序排列（segment id 数组），决定路径前进方向

### `PathPoint`

```ts
interface PathPoint {
  x: number;
  y: number;
  z?: number;   // 可选
}
```

### `PathSegment`

```ts
type SegmentType = 'line' | 'arc' | 'bezier';

type PathSegment = LineSegment | ArcSegment | BezierSegment;

interface LineSegment {
  type: 'line';
  point_ids: [string, string];
}

interface ArcSegment {
  type: 'arc';
  point_ids: [string, string, string];
}

interface BezierSegment {
  type: 'bezier';
  point_ids: [string, string, ...string[]];
}
```

### 选择类型

```ts
type PathSelectionId = `path_point:${string}` | `path_segment:${string}`;

type EntityTargetId =
  | 'track'
  | 'start_pose'
  | `cone:${number}`
  | PathSelectionId;

type SelectionFilter = 'all' | 'cone' | 'path_point' | 'path_segment';
```

### `ValidationIssue`

```ts
interface ValidationIssue {
  id: string;
  path: string;
  message: string;
  severity: 'error' | 'warning';
  targetId?: EntityTargetId;
}
```

---

## 5. Segment 注册表与渲染源

来自：`trackApi.segments`（模块：`src/domain/segments.ts`）

### `SEGMENT_REGISTRY`

```ts
const SEGMENT_REGISTRY: Record<SegmentType, SegmentDefinition> = {
  line:   { type: 'line',   label: 'Line',   pointCount: { min: 2, max: 2 }, buildGeometry: buildLineGeometry },
  arc:    { type: 'arc',    label: 'Arc',    pointCount: { min: 3, max: 3 }, buildGeometry: buildArcGeometry },
  bezier: { type: 'bezier', label: 'Bezier', pointCount: { min: 2 },        buildGeometry: buildBezierGeometry },
};
```

### `SegmentRenderSource`

```ts
interface SegmentRenderSource {
  segmentId: string;
  type: SegmentType | string;
  pointIds: string[];
  startPointId?: string;
  endPointId?: string;
  sourcePoints: PathPoint[];
  sampledPoints: PathPoint[];
  pathData: string;             // SVG path d 字符串
  warnings: SegmentRenderIssue[];
  errors: SegmentRenderIssue[];
}
```

### `buildSegmentRenderSource(track, segmentId): SegmentRenderSource`

为单个 segment 构建渲染源。解析 segment 定义、验证点数、解析引用点、调用几何构建函数。

### `buildPathRenderSources(track): SegmentRenderSource[]`

按 `path.order` 返回所有 segment 的渲染源列表。这是画布渲染的主入口。

### `getSegmentEndpoints(segment): SegmentEndpoints`

```ts
interface SegmentEndpoints {
  startPointId?: string;   // point_ids[0]
  endPointId?: string;     // point_ids[last]
}
```

### `validateSegmentPointCount(type, pointCount): SegmentPointCountValidation`

```ts
interface SegmentPointCountValidation {
  valid: boolean;
  actual: number;
  expected: string;
  message?: string;
}
```

### `isSupportedSegmentType(type): type is SegmentType`

类型守卫，检查字符串是否为支持的 segment type。

### `getSegmentDefinition(type): SegmentDefinition | undefined`

按 type 查找 segment 注册表条目。

### `SegmentRenderIssue`

```ts
type SegmentRenderIssueCode =
  | 'missing-segment'
  | 'unsupported-segment-type'
  | 'invalid-point-count'
  | 'missing-point'
  | 'invalid-point'
  | 'arc-collinear';

interface SegmentRenderIssue {
  code: SegmentRenderIssueCode;
  message: string;
  segmentId: string;
  pointId?: string;
  pointIds?: string[];
}
```

---

## 6. defaults 接口

来自：`trackApi.defaults`

### `createEmptyTrack(): TrackData`

生成一条空白赛道（Phase 2 格式）。

特点：

- `track_name = 'untitled_track'`
- `start_pose.z = 0.24`
- `cones = []`
- `path` 包含默认 line segment：
  - `path.points`：`{ start: { x:0, y:0 }, end: { x:1, y:0 } }`
  - `path.segments`：`{ main: { type:'line', point_ids:['start','end'] } }`
  - `path.order`：`['main']`

### `createDefaultCone(index: number): Cone`

生成默认 cone：

- 名称自动按 `cone_001` 形式生成
- 默认 `color = blue`
- 默认 `size = small`

### `createDefaultPathPoint(): PathPoint`

生成默认路径点：

- `x = 0`
- `y = 0`
- `z = 0`

---

## 7. validators 接口

来自：`trackApi.validators`

### `validateTrack(track: TrackData): ValidationIssue[]`

用于做基础校验。Phase 2 校验规则：

- `track_name` 是否为空
- `start_pose` 数值是否合法
- `cones` 是否为数组及其内容
- `end_point` 数值是否合法（如存在）
- **path 校验**（见下方）

path 子结构校验：

- `path` 为必填对象；缺失 → error
- `path.points` 必须为非空对象
- `path.segments` 必须为非空对象
- segment type 必须是 `line` / `arc` / `bezier`
- segment `point_ids` 点数量匹配类型规则
- `point_ids` 中所有 id 指向存在的 path point
- `path.order` 为非空数组、元素唯一、所有 id 存在于 segments 中
- 相邻 segment 首尾相连
- 禁止 `path.closed` 字段

返回值是 `ValidationIssue[]`。

### `coerceTrackData(input: unknown): TrackData`

用于把外部输入"整理"成可编辑器消费的 `TrackData`。

Phase 2 行为：

- 若输入缺少 `path` 顶层字段 → **抛出 `Error`**，拒绝旧格式
- 对 path.points / path.segments 做深拷贝
- 对 point_ids 数组做浅拷贝
- 插补缺失的默认值

**注意**：这是**轻量校验**，不是完整 JSON Schema 运行时校验。

---

## 8. operations 接口

来自：`trackApi.operations`

这是最适合"命令式改赛道"的一层。所有函数都：

- 输入 `TrackData`
- 返回新的 `TrackData`（或包含新 track 的结果对象）
- 不修改原对象

---

### 8.1 赛道级操作

#### `setTrackName(track, trackName): TrackData`

修改赛道名称。

#### `patchStartPose(track, patch): TrackData`

对 `start_pose` 做局部更新。

```ts
const next = trackApi.operations.patchStartPose(track, {
  x: 10,
  yaw: Math.PI / 2,
});
```

---

### 8.2 Cone 操作

#### `patchCone(track, index, patch): TrackData`

更新某个 cone。

#### `batchPatchCones(track, indexes, patch): TrackData`

批量修改多个 cone。

#### `addCone(track, patch?): { track, index }`

新增 cone，返回新 track 和新 cone 的索引。

---

### 8.3 Path Point 操作

#### `patchPathPoint(track, pointId, patch): TrackData`

更新 path point 的字段（x / y / z）。

```ts
const next = trackApi.operations.patchPathPoint(track, 'start', {
  x: 5,
  y: 2,
});
```

#### `renamePathPoint(track, oldId, newId): TrackData`

重命名 path point，**自动更新所有引用该点的 segment 的 point_ids**。

若 `newId` 长度为零、或 `oldId === newId`、或 `newId` 已存在、或 `oldId` 不存在，则返回原 track。

#### `addPathPoint(track, point?): { track, pointId }`

新增 path point。自动生成 id（格式：`point_001`、`point_002`...）。

```ts
const result = trackApi.operations.addPathPoint(track, { x: 5, y: 10 });
const nextTrack = result.track;
const newPointId = result.pointId; // e.g. 'point_003'
```

#### `removePathPoint(track, pointId): RemovePathPointResult`

删除 path point。若该点被任何 segment 引用 → 拒绝删除。

```ts
interface RemovePathPointResult {
  track: TrackData;
  removed: boolean;
  reason?: 'point-not-found' | 'point-referenced';
  referencingSegmentIds: string[];
}
```

---

### 8.4 Path Segment 操作

#### `patchPathSegment(track, segmentId, patch): TrackData`

更新 path segment 的 `type` 和 / 或 `point_ids`。

```ts
const next = trackApi.operations.patchPathSegment(track, 'first_segment', {
  type: 'arc',
  point_ids: ['start', 'mid', 'end'],
});
```

规则：
- 若 `patch.point_ids` 中任何 id 不存在 → 返回原 track
- 若 type + point_ids 组合不合法 → 返回原 track
- segment type 和 point_ids 经 `createPathSegment` 验证后创建

#### `addPathSegment(track, type, pointIds?): AddPathSegmentResult`

新增 path segment。若未提供 `pointIds`，自动创建所需点数的新 path points。

```ts
interface AddPathSegmentResult {
  track: TrackData;
  segmentId?: string;
  added: boolean;
  reason?: 'invalid-point-count' | 'missing-point';
}
```

新 segment 自动追加到 `path.order` 末尾。

#### `removePathSegment(track, segmentId): TrackData`

删除 path segment，同时从 `path.order` 中移除该项。

#### `movePathOrder(track, segmentId, target): TrackData`

调整 segment 在 `path.order` 中的位置。

```ts
type PathOrderMoveTarget = 'up' | 'down' | 'start' | 'end' | number;
```

---

### 8.5 批量对象操作

#### `moveEntities(track, updates): TrackData`

批量移动对象。`PositionUpdate` 支持：

```ts
type PositionUpdate =
  | { targetId: 'start_pose'; x: number; y: number }
  | { targetId: `cone:${number}`; x: number; y: number }
  | { targetId: `path_point:${string}`; x: number; y: number };
```

#### `removeEntities(track, selectedIds): TrackData`

批量删除选中对象。支持删除：

- `cone:*`
- `path_point:*`（被 segment 引用时拒绝）
- `path_segment:*`

不会删除 `track` 或 `start_pose`。

#### `copyEntities(track, selectedIds): ClipboardSnapshot | null`

提取可复制对象到内部剪贴板。支持复制：

- `cone:*`
- `path_point:*`（附带 id → point 映射）
- `path_segment:*`（保留 type 和 point_ids）

```ts
interface ClipboardSnapshot {
  cones: Cone[];
  pathPoints: ClipboardPathPoint[];
  pathSegments: ClipboardPathSegment[];
}
```

#### `pasteClipboard(track, { clipboard, offsetX?, offsetY? }): { track, selectedIds }`

粘贴剪贴板内容。特点：

- 新对象名去重（自动生成新 id）
- path points 引用自动重映射
- 默认带轻微偏移（避免与原对象重叠）
- 返回新 track 和新对象的 selectedIds

#### `rotateSelection(track, { selectedIds, angleRad, origin? }): TrackData`

围绕选中对象组包围盒中心旋转整组。支持 path points、cones、start_pose。

---

## 9. transforms 接口

来自：`trackApi.transforms`

### `translateTrack(track, { dx, dy }): TrackData`

平移整条赛道（包括 `path.points`、`cones`、`start_pose`）。

### `rotateTrack(track, { angleRad, origin? }): TrackData`

围绕某原点旋转整条赛道。同步更新 `yaw` 和 path points 的 xy。

### `scaleTrack(track, { scale, origin? }): TrackData`

围绕某原点缩放整条赛道。不修改 cone 的 `size` 字段。

### `mirrorTrack(track, { axis, origin? }): TrackData`

按 `x` 或 `y` 轴镜像整条赛道。同步修正 `yaw` 和 path points。

---

## 10. generators 接口

来自：`trackApi.generators`（模块：`src/domain/generators.ts`）

### `generateStraightTrack(params): TrackData`

生成一条直道赛道。

```ts
interface StraightTrackParams {
  trackName: string;
  length: number;
  laneWidth: number;
  coneSpacing: number;
  startX?: number;
  startY?: number;
  startYaw?: number;
  leftColor?: ConeColor;
  rightColor?: ConeColor;
  coneSize?: ConeSize;
  includePathPoints?: boolean;   // 默认 true：沿中线追加 path points
}
```

返回的 track 包含默认 path（一个 line segment）；`includePathPoints` 为 true 时
沿中线追加 path points（仅点，不建 segment）。

### `generateCircleTrack(params): TrackData`

生成一条圆形赛道。

```ts
interface CircleTrackParams {
  trackName: string;
  radius: number;
  laneWidth: number;
  coneSpacing: number;
  centerX?: number;
  centerY?: number;
  startAngleRad?: number;
  leftColor?: ConeColor;
  rightColor?: ConeColor;
  coneSize?: ConeSize;
  includePathPoints?: boolean;   // 默认 true：沿中线追加 path points
}
```

---

## 11. spline 接口

来自：`trackApi.spline`（模块：`src/domain/spline.ts`）

### `buildPathFromThroughPoints(throughPoints, closed): TrackPath`

由穿越点序列生成完整 `path`（points + segments + order）：

```ts
interface ThroughPoint {
  x: number;
  y: number;
  lineToNext?: boolean;  // true：本点到下一点之间存为精确 line 段
}
```

- 均匀 Catmull-Rom（张力 0.5）求切线，闭式转三次 bezier 链，接头 G1 由构造保证
- `closed = true` 时末段终点复用首点 id（结构性闭环），要求至少 3 个点；开环至少 2 个点
- 点数不足时抛出 `Error`
- 是"绘制中线"工具与锥桶草稿生成器共用的数学核心

### `extractThroughPoints(path): { points: ThroughPoint[]; closed: boolean }`

从现有 path 抽取穿越点序列（"重新平滑"命令的逆向入口）。**有损**：只保留各段
共享端点位置与 line 跨标记，手调过的 bezier 控制柄被丢弃；path 含 arc 段或
段间不连通时抛出 `Error`。CR 生成的链 extract→rebuild 可逐字节还原。

### `classifyPathPoints(path): PathPointClassification`

（位于 `trackApi.segments`）结构推断路径点角色：

```ts
interface PathPointClassification {
  controlPointIds: Set<string>;                 // 仅作 bezier 中间控制点的点
  handleLinks: { controlId; junctionId; segmentId }[];  // 控制柄→接头连线
  junctionHandles: Map<string, string[]>;       // 接头 → 联动控制柄
  controlOwners: Map<string, string[]>;         // 控制柄 → 所属段
}
```

---

## 12. 推荐调用顺序

如果你要写算法，推荐按下面顺序组合：

1. `defaults` / `generators` 生成基础赛道
2. `transforms` 做几何变换
3. `operations` 做局部增删改（path points、segments、cones）
4. `validators` 做结果校验

示例：

```ts
import { trackApi } from '../src/domain/trackApi';

let track = trackApi.generators.generateStraightTrack({
  trackName: 'demo',
  length: 30,
  laneWidth: 3,
  coneSpacing: 3,
});

track = trackApi.transforms.rotateTrack(track, {
  angleRad: Math.PI / 6,
});

// 添加 arc segment
const arcResult = trackApi.operations.addPathSegment(track, 'arc');
track = arcResult.track;

// 修改 path point 位置
track = trackApi.operations.patchPathPoint(track, 'point_001', {
  x: 15,
  y: 3,
});

// 构建渲染源（供画布使用）
const renderSources = trackApi.segments.buildPathRenderSources(track);

// 校验
const issues = trackApi.validators.validateTrack(track);
```

---

## 13. 当前不建议的调用方式

后续算法或外部逻辑里，**不建议**：

- 直接操作 React state
- 直接 dispatch `editorReducer` action
- 直接在组件里拼 `TrackData`
- 使用不包含 `path` 字段的旧格式赛道数据

推荐做法是：

- 先走 `trackApi.*`
- 结果稳定后再交给 UI 展示

---

## 14. 后续可继续补的接口层

如果后面继续增强接口能力，建议优先补：

1. `src/domain/naming.ts`
   - 自动命名
   - 重编号
   - 左右 cone 命名规范

2. `src/domain/layouts.ts`
   - 更复杂的赛道布局生成
   - figure8 / slalom / 自定义中心线

3. `src/domain/exporters.ts`
   - 导出 CSV
   - 导出简化版 JSON
   - 其他格式适配

4. 扩展 segment 类型
   - hermite、nurbs 等曲线类型
   - 自定义采样精度配置
