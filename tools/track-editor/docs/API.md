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
  mid_points?: Point3D[];
}
```

### `Pose3D`

```ts
interface Pose3D {
  x: number;
  y: number;
  z: number;
  roll: number;
  pitch: number;
  yaw: number;
}
```

### `Cone`

```ts
interface Cone extends Pose3D {
  name: string;
  color: 'blue' | 'red' | 'yellow';
  size: 'big' | 'small';
}
```

### `Point3D`

```ts
interface Point3D {
  x: number;
  y: number;
  z: number;
}
```

---

## 4. defaults 接口

来自：`trackApi.defaults`

### `createEmptyTrack(): TrackData`

生成一条空白赛道。

特点：

- `track_name = 'untitled_track'`
- `start_pose.z = 0.24`
- `cones = []`
- `mid_points = []`

### `createDefaultCone(index: number): Cone`

生成默认 cone：

- 名称自动按 `cone_001` 形式生成
- 默认 `color = blue`
- 默认 `size = small`

### `createDefaultMidPoint(): Point3D`

生成默认中点：

- `x = 0`
- `y = 0`
- `z = 0`

---

## 5. validators 接口

来自：`trackApi.validators`

### `validateTrack(track: TrackData): ValidationIssue[]`

用于做基础校验。

当前会检查：

- `track_name` 是否为空
- `start_pose` 数值是否合法
- `cones` 是否为数组
- cone 的 `name / color / size / xyz / rpy`
- `mid_points` 数值是否合法

注意：

- 当前是**轻量校验**，不是完整 JSON Schema 运行时校验
- 返回值是 `ValidationIssue[]`

### `coerceTrackData(input: unknown): TrackData`

用于把外部输入“整理”成可编辑器消费的 `TrackData`。

适合场景：

- 读取 JSON 后做容错
- 外部算法输出可能字段不完整时做一次兜底

---

## 6. operations 接口

来自：`trackApi.operations`

这是最适合“命令式改赛道”的一层。所有函数都：

- 输入 `TrackData`
- 返回新的 `TrackData`
- 不修改原对象

### `setTrackName(track, trackName): TrackData`

修改赛道名称。

### `patchStartPose(track, patch): TrackData`

对 `start_pose` 做局部更新。

示例：

```ts
const next = trackApi.operations.patchStartPose(track, {
  x: 10,
  yaw: Math.PI / 2,
});
```

### `patchCone(track, index, patch): TrackData`

更新某个 cone。

示例：

```ts
const next = trackApi.operations.patchCone(track, 3, {
  color: 'yellow',
  x: 5,
  y: 2,
});
```

### `patchMidPoint(track, index, patch): TrackData`

更新某个中点。

### `batchPatchCones(track, indexes, patch): TrackData`

批量修改多个 cone。

当前适合用于：

- 批量改 `color`
- 批量改 `size`
- 批量改 `z / roll / pitch / yaw`

示例：

```ts
const next = trackApi.operations.batchPatchCones(track, [0, 1, 2], {
  color: 'yellow',
  size: 'big',
});
```

### `batchPatchMidPoints(track, indexes, patch): TrackData`

批量修改多个中点。

当前最适合的场景是统一改 `z`。

### `addCone(track, patch?): { track, index }`

新增 cone，并返回：

- `track`：更新后的赛道
- `index`：新 cone 的索引

示例：

```ts
const result = trackApi.operations.addCone(track, {
  x: 3,
  y: 4,
  color: 'red',
});

const nextTrack = result.track;
const newIndex = result.index;
```

### `addMidPoint(track, patch?): { track, index }`

新增中点，返回方式与 `addCone` 相同。

### `moveEntities(track, updates): TrackData`

批量移动对象。

适合：

- 多选拖动
- 算法批量平移局部对象

更新项格式：

```ts
type PositionUpdate =
  | { targetId: 'start_pose'; x: number; y: number }
  | { targetId: `cone:${number}`; x: number; y: number }
  | { targetId: `mid_point:${number}`; x: number; y: number };
```

### `removeEntities(track, selectedIds): TrackData`

批量删除选中对象。

当前会删除：

- `cone:*`
- `mid_point:*`

不会删除：

- `track`
- `start_pose`

### `copyEntities(track, selectedIds): ClipboardSnapshot | null`

从当前赛道中提取可复制对象，返回内部剪贴板快照。

当前支持复制：

- `cone:*`
- `mid_point:*`

当前不支持复制：

- `track`
- `start_pose`

如果选中内容里没有可复制对象，返回 `null`。

### `pasteClipboard(track, { clipboard, offsetX?, offsetY? }): { track, selectedIds }`

把内部剪贴板中的对象粘贴到当前赛道里。

特点：

- 会生成新的对象
- 默认会附带轻微偏移，避免与原对象完全重叠
- 返回新的 `track`
- 返回新对象对应的 `selectedIds`

### `rotateSelection(track, { selectedIds, angleRad }): TrackData`

围绕当前选中对象包围盒中心，对选中组整体旋转。

当前行为：

- 纯 cone 组：旋转位置，并同步更新 cone 的 `yaw`
- 纯 mid_point 组：旋转位置
- 混合组：cone 与 mid_point 一起绕同一个中心旋转
- 如果包含 `start_pose`，会同时旋转 `start_pose` 并更新其 `yaw`

注意：

- 旋转中心不是世界原点，而是当前选中对象集合的包围盒中心
- `angleRad` 单位是弧度
- 如果需要更稳定的交互式旋转，推荐用“开始时缓存快照 + 拖动时基于快照反复调用本接口”的方式，而不是每帧累积旋转当前结果

---

## 7. transforms 接口

来自：`trackApi.transforms`

这是“整条赛道几何变换层”。

### `translateTrack(track, { dx, dy }): TrackData`

平移整条赛道：

- `start_pose`
- `cones`
- `mid_points`

### `rotateTrack(track, { angleRad, origin? }): TrackData`

围绕某个原点旋转整条赛道。

特点：

- 会同步旋转位置
- 会同步更新 `yaw`
- 若不传 `origin`，默认用 `start_pose.x/y`

### `scaleTrack(track, { scale, origin? }): TrackData`

围绕某个原点缩放整条赛道。

特点：

- 会缩放位置
- **不会**修改 cone 的 `size` 字段
- 若不传 `origin`，默认用 `start_pose.x/y`

### `mirrorTrack(track, { axis, origin? }): TrackData`

按 `x` 或 `y` 轴镜像整条赛道。

特点：

- 会镜像位置
- 会同步修正 `yaw`

参数：

```ts
axis: 'x' | 'y'
```

---

## 8. generators 接口

来自：`trackApi.generators`

这是“参数化赛道生成层”。

### `generateStraightTrack(params): TrackData`

生成一条直道赛道。

参数：

```ts
{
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
  includeMidPoints?: boolean;
}
```

### `generateCircleTrack(params): TrackData`

生成一条圆形赛道。

参数：

```ts
{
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
  includeMidPoints?: boolean;
}
```

---

## 9. 推荐调用顺序

如果你要写算法，推荐按下面顺序组合：

1. `defaults` / `generators` 生成基础赛道
2. `transforms` 做几何变换
3. `operations` 做局部增删改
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

track = trackApi.transforms.translateTrack(track, {
  dx: 10,
  dy: -5,
});

track = trackApi.operations.addCone(track, {
  name: 'extra_cone',
  color: 'yellow',
  size: 'big',
  x: 15,
  y: 2,
}).track;

const issues = trackApi.validators.validateTrack(track);
```

---

## 10. 当前不建议的调用方式

后续算法或外部逻辑里，**不建议**：

- 直接操作 React state
- 直接 dispatch `editorReducer` action
- 直接在组件里拼 `TrackData`

推荐做法是：

- 先走 `trackApi.*`
- 结果稳定后再交给 UI 展示

---

## 11. 后续可继续补的接口层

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
