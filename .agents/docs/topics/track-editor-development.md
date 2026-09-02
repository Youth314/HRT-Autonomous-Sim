# Track Editor 开发文档

## 1. 目标

本工具的核心目标不是一次做满，而是保证：

1. **基础版可用**
2. **后续修改尽量只做增量改动**
3. **主应用不与具体项目结构强耦合**
4. **通过附加适配文件/脚本绑定不同项目**

## 2. 架构原则

### 2.1 零耦合原则

主应用代码不直接依赖某个具体仓库的目录扫描能力。

也就是说：

- 不在 React 组件里直接写死读取具体项目赛道目录（当前默认适配的是 `src/has/has_description/tracks/default`）
- 不依赖浏览器直接访问用户本地目录
- 不把"项目目录结构"写死在界面逻辑里

项目绑定通过以下两层完成：

1. `public/config/default.json`：工具默认配置
2. `public/project-config.json`：项目适配配置（由脚本生成）

### 2.2 增量扩展原则

新增功能时，优先遵守：

- 在现有 state 结构上扩展
- 在现有组件边界上扩展
- 在现有配置格式上向后兼容扩展

避免：

- 推倒重写整个 store
- 把组件间职责重新打乱
- 因为加一个功能就引入重型依赖

## 3. Phase 2 路径数据模型

### 3.1 顶层结构

Phase 2 在 `TrackData` 上引入必填的 `path: TrackPath` 字段：

```ts
interface TrackPath {
  points: Record<string, PathPoint>;
  segments: Record<string, PathSegment>;
  order: string[];
}
```

- `points`：路径点字典，key 为点 id（如 `"start"`、`"line_end"`）
- `segments`：路径段字典，key 为段 id（如 `"first_segment"`）
- `order`：段的有序排列，决定路径前进方向

### 3.2 路径点（PathPoint）

```ts
interface PathPoint {
  x: number;
  y: number;
  z?: number;   // 可选
}
```

- `x`/`y` 必填且须为有限数字
- `z` 可选，不存在时等同于未定义

### 3.3 路径段（PathSegment）

三段联合类型：

```ts
type PathSegment = LineSegment | ArcSegment | BezierSegment;

interface LineSegment   { type: 'line';   point_ids: [string, string]; }
interface ArcSegment    { type: 'arc';    point_ids: [string, string, string]; }
interface BezierSegment { type: 'bezier'; point_ids: [string, string, ...string[]]; }
```

| 类型    | 最少点数 | 最多点数 |
|---------|---------|---------|
| line    | 2       | 2       |
| arc     | 3       | 3       |
| bezier  | 2       | 无上限   |

### 3.4 闭合性推导

路径闭合性不存储在数据中。`path.order` 中首个 segment 的 `start` 点与最后一个 segment 的 `end` 点相同时即为闭合。

**重要**：JSON 中不得出现 `path.closed` 字段。校验器会将此视为错误。UI 中的开闭合状态从 order 端点推导显示。

## 4. Segment 注册表与渲染源

### 4.1 Segment 注册表（`src/domain/segments.ts`）

`SEGMENT_REGISTRY` 是一个由 segment type 到 `SegmentDefinition` 的映射：

```ts
interface SegmentDefinition {
  type: SegmentType;
  label: string;
  pointCount: SegmentPointCountRule;    // { min, max? }
  buildGeometry: SegmentGeometryBuilder; // (input) → { sampledPoints, pathData, warnings }
}

const SEGMENT_REGISTRY: Record<SegmentType, SegmentDefinition> = {
  line:   { type: 'line',   label: 'Line',   pointCount: { min: 2, max: 2 }, buildGeometry: buildLineGeometry },
  arc:    { type: 'arc',    label: 'Arc',    pointCount: { min: 3, max: 3 }, buildGeometry: buildArcGeometry },
  bezier: { type: 'bezier', label: 'Bezier', pointCount: { min: 2 },        buildGeometry: buildBezierGeometry },
};
```

几何构建算法：
- **line**：直接取两点，生成 `M x1 y1 L x2 y2`
- **arc**：外接圆求解（circumcircle），采样 32 个点。三点共线时回落为直线并产生 `arc-collinear` warning
- **bezier**：De Casteljau 算法采样 32 个点

> 注：32 是**预览渲染**的采样密度；曲线契约的权威打平密度为 N=64
>（见 `src/schema/track_path_spec.md` §3），预览属于规格允许的非权威偏差。

### 4.2 渲染源模式（Render Source）

每个 segment 通过 `buildSegmentRenderSource(track, segmentId)` 解析为 `SegmentRenderSource`：

```ts
interface SegmentRenderSource {
  segmentId: string;
  type: SegmentType | string;
  pointIds: string[];       // 引用的点 id
  startPointId?: string;    // point_ids[0]
  endPointId?: string;      // point_ids[last]
  sourcePoints: PathPoint[]; // 解析后的源点
  sampledPoints: PathPoint[]; // 采样后的渲染点
  pathData: string;          // SVG path d 字符串
  warnings: SegmentRenderIssue[];
  errors: SegmentRenderIssue[];
}
```

批量入口：`buildPathRenderSources(track)` 按 `path.order` 遍历并返回所有 segment 的渲染源。

错误码（`SegmentRenderIssueCode`）：
- `missing-segment`：segment id 不存在
- `unsupported-segment-type`：type 不在注册表中
- `invalid-point-count`：点数量不符合该 type 的规则
- `missing-point`：point_ids 引用了不存在的 path point
- `invalid-point`：被引用点的坐标非有限
- `arc-collinear`：三点共线，渲染回落为直线

画布（`Canvas.tsx`）使用 `buildPathRenderSources` 的结果绘制可见路径（`pathData`）和不可见点击目标。

## 5. 校验器与 Schema 分离

### 5.1 运行时校验器（`src/domain/validators.ts`）

自定义轻量校验器，输出 `ValidationIssue[]`。Phase 2 新增的校验规则：

- `path` 为必填字段；缺失则抛出错误
- `path.points` 和 `path.segments` 必须为非空对象
- segment type 必须是 `line` / `arc` / `bezier`
- segment point 数量符合对应规则
- `point_ids` 中的每个 id 必须指向存在的 path point
- `path.order` 必须为非空数组，元素唯一，且每个 id 都存在于 segments 中
- 相邻 segment 在 order 中必须首尾相连
- **禁止** `path.closed` 字段存在
- `coerceTrackData()` 遇到缺少 `path` 的旧格式数据会抛出异常

### 5.2 Schema 与契约文件（`src/schema/`，同步副本）

track.json 的 schema 与曲线数学规格的**唯一权威源在 HAS 工作区的 `src/has/has_core/schemas/`**
（运行时 TrackProvider 是最终消费者）。editor 侧 `src/schema/` 下的以下文件由
`npm run generate:project-config` 从权威源**单向拷贝**而来，**不得手改**：

- `track.schema.json` — 权威 track schema（draft 2020-12）：`path` 为必填、
  `mid_points` 标记 deprecated（仅作遗留降级数据源）、含可选 `end_point`
- `track_path_spec.md` — 曲线数学规格（line/arc/bezier 定义、闭环结构性推导、
  等弧长采样算法），C++/TS/Python 三端共同遵守的硬契约
- `testdata/path_golden.json` — 采样黄金测试向量（4 用例，容差 1e-6）

schema 统一到 has_core 之前 editor 自行起草的草稿 `path-track.schema.json`
已被同步副本取代并删除（历史可在 git 中找回）。

**注意**：编辑器不在运行时进行 JSON Schema 验证，运行时校验由 `validators.ts`
独立完成；schema 文件在 editor 侧只作为契约参考文档。

### 5.3 无 JSONC 运行时支持

编辑器不解析 JSONC（带注释的 JSON）。所有通过文件选择器读取的文件、通过适配脚本复制的文件，均假定为严格 JSON。Schema 文件使用标准 JSON（`.json` 扩展名），不依赖 JSONC 解析器。

## 6. 当前目录结构

```text
tools/track-editor/
├── docs/
│   ├── API.md
│   ├── USAGE.md
│   └── DEVELOPMENT.md
├── public/
│   ├── config/
│   │   └── default.json
│   ├── project-config.json
│   └── project-data/
│       └── tracks/
├── scripts/
│   └── generate-project-config.mjs
├── src/
│   ├── components/
│   │   ├── Canvas.tsx
│   │   ├── ErrorPanel.tsx
│   │   ├── PropertyPanel.tsx
│   │   ├── Toolbar.tsx
│   │   └── TrackSelector.tsx
│   ├── config/
│   │   └── types.ts
│   ├── domain/
│   │   ├── defaults.ts
│   │   ├── generators.ts
│   │   ├── operations.ts
│   │   ├── segments.ts        ← Phase 2: segment 注册表与渲染源
│   │   ├── spline.ts          ← 绘制中线核心：Catmull-Rom → bezier 链
│   │   ├── trackApi.ts
│   │   ├── transforms.ts
│   │   └── validators.ts
│   ├── schema/
│   │   ├── track.schema.json          ← 同步副本：权威 schema（源：has_core/schemas）
│   │   ├── track_path_spec.md         ← 同步副本：曲线数学规格（跨语言硬契约）
│   │   └── testdata/
│   │       └── path_golden.json       ← 同步副本：采样黄金测试向量
│   ├── store/
│   │   ├── editorReducer.ts
│   │   └── useEditorStore.ts
│   ├── types/
│   │   └── track.ts
│   ├── utils/
│   │   ├── config.ts
│   │   ├── fileHandlers.ts
│   │   └── geometry.ts
│   ├── App.tsx
│   ├── main.tsx
│   └── styles.css
├── README.md
├── index.html
├── package.json
├── tsconfig.json
└── vite.config.ts
```

### Phase 2 新增文件

- `src/domain/segments.ts` — segment 注册表、渲染源构建、几何算法（circumcircle、De Casteljau）
- `src/schema/path-track.schema.json` — Phase 2 路径赛道 JSON Schema 定义（后被 has_core 同步副本取代并删除，见 §5.2）

### Phase 2 重大修改文件

- `src/types/track.ts` — 新增 `TrackPath`、`PathPoint`、`PathSegment`、`SegmentType`、`PathSelectionId`、更新 `EntityTargetId` 和 `SelectionFilter`
- `src/domain/operations.ts` — 新增 `patchPathPoint`、`renamePathPoint`、`addPathPoint`、`removePathPoint`、`patchPathSegment`、`addPathSegment`、`removePathSegment`、`movePathOrder` 等路径操作
- `src/domain/validators.ts` — 新增 `validatePath()`、更新 `coerceTrackData()` 拒绝旧格式
- `src/domain/defaults.ts` — `createEmptyTrack()` 现包含默认 `path`（一个 line segment）
- `src/domain/generators.ts` — generator 使用 `addPathPoint` 生成路径点
- `src/store/editorReducer.ts` — 新增 path-related actions（`updatePathPoint`、`renamePathPoint`、`updatePathSegment`、`addPathSegment`、`movePathOrder`）
- `src/components/Canvas.tsx` — 渲染 path segments 曲线和点击目标
- `src/components/PropertyPanel.tsx` — path point 和 path segment 编辑 UI
- `src/components/ErrorPanel.tsx` — 显示 path 校验错误
- `src/components/Toolbar.tsx` — 工具模式更新（模式 3 改为 Path Point），新增 path 操作按钮

## 7. 核心模块说明

### 7.1 `src/types/track.ts`

定义核心数据模型。Phase 2 新增：

- `PathPoint`、`PathSegment`（及其子类型 `LineSegment`/`ArcSegment`/`BezierSegment`）
- `TrackPath`（`points`/`segments`/`order`）
- `SegmentType` 联合类型（`'line' | 'arc' | 'bezier'`）
- `PathSelectionId`、更新 `EntityTargetId`（新增 `path_point:*` 和 `path_segment:*`）
- `SelectionFilter` 新增 `'path_point'` 和 `'path_segment'`

如果 JSON 结构变化，**优先先改这里**。

### 7.2 `src/domain/defaults.ts`

用于：

- 创建空白 track（现包含默认 `path`：一个 `line` segment，两个点 `start`→`end`）
- 创建默认 cone
- 创建默认 path point（`{ x: 0, y: 0, z: 0 }`）

新增默认字段时，必须同步更新这里。

### 7.3 `src/domain/segments.ts`（Phase 2 新增）

**这是 Phase 2 的核心模块**，包含：

- `SEGMENT_REGISTRY`：segment 类型注册表，定义每种类型的标签、点数约束和几何构建函数
- `buildSegmentRenderSource(track, segmentId)`：为单个 segment 构建渲染源（解析点、验证点数、调用几何 builder）
- `buildPathRenderSources(track)`：按 `path.order` 返回所有 segment 的渲染源列表
- `classifyPathPoints(path)`：结构推断路径点角色——只作为 bezier 段中间点使用的
  点是控制柄（画布默认隐藏、不参与框选、随所连接头联动平移），段端点是穿越点；
  arc 中点在曲线上，不算控制柄
- `getSegmentEndpoints(segment)`：提取 segment 的起止点 id
- `validateSegmentPointCount(type, pointCount)`：校验点数是否匹配类型
- `isSupportedSegmentType(type)`、`getSegmentDefinition(type)`：类型检查与查询
- 几何算法：circumcircle 外接圆求解、De Casteljau 贝塞尔采样、角度归一化

**扩展新 segment 类型**的步骤：
1. 在 `SEGMENT_REGISTRY` 中添加条目
2. 实现 `buildGeometry` 函数（返回 `{ sampledPoints, pathData, warnings }`）
3. 在 `src/types/track.ts` 中添加对应的 `SegmentType` 值和类型定义
4. 在权威源 `src/has/has_core/schemas/`（schema + `track_path_spec.md` + 黄金向量）中
   定义新类型——这是跨语言契约变更，需 C++/TS/Python 三端同步实现，
   再经适配脚本同步到 editor 副本；**不得**直接改 `src/schema/` 下的副本
5. 在 `src/domain/validators.ts` 的 `segmentTypes` 数组中添加新类型

### 7.4 `src/domain/operations.ts`

这是当前最重要的**领域纯函数层**。

Phase 2 新增路径操作：

- `patchPathPoint(track, pointId, patch)` — 更新 path point
- `renamePathPoint(track, oldId, newId)` — 重命名并更新所有引用该点的 segment
- `addPathPoint(track, point?)` — 新增 path point（自动生成 id）
- `removePathPoint(track, pointId)` — 删除 path point（若被 segment 引用则拒绝）
- `patchPathSegment(track, segmentId, patch)` — 更新 segment type/point_ids
- `addPathSegment(track, type, pointIds?)` — 新增 path segment（无 pointIds 时自动创建所需点数的新点）
- `removePathSegment(track, segmentId)` — 删除 path segment 并从 order 中移除
- `movePathOrder(track, segmentId, target)` — 在 order 中移动 segment（支持 'up'/'down'/'start'/'end'/数字索引）

已有操作更新：
- `moveEntities`：支持 `path_point:*` 目标
- `removeEntities`：支持删除 path points 和 path segments（points 被引用时拒绝删除）
- `copyEntities` / `pasteClipboard`：支持复制/粘贴 path points 和 segments
- `rotateSelection`：旋转时同时处理 path points 的位置

### 7.5 `src/domain/generators.ts`

算法式生成赛道。生成器主要关注 cone 布局，path 数据由用户手动编辑。

### 7.6 `src/domain/trackApi.ts`

对外统一导出接口收口层，包含 `defaults` / `validators` / `operations` /
`transforms` / `generators` / `segments` 六个分组。外部调用与新增领域能力
应经它访问；UI 组件内部可以直接从模块导入。

### 7.7 `src/domain/transforms.ts`

几何变换接口层。Phase 2 变更：变换操作会同时处理 `path.points`（path points 的 xy 与 cones 一并平移/旋转/缩放/镜像）。

### 7.8 `src/domain/validators.ts`

Phase 2 新增 `validatePath()` 函数，全面校验 path 子结构。关键规则：

- path 为必填字段
- path.points / path.segments 为非空对象
- segment type 和点数量校验
- point_ids 引用完整性校验
- path.order 唯一性和存在性校验
- 相邻 segment 连通性校验
- 禁止 `closed` 字段

`coerceTrackData()` 更新：遇到旧格式（无 `path` 字段）直接 `throw Error`，拒绝加载。
另外它只保留已知字段——旧文件中的 `mid_points`（已废弃的离散中线字段）在加载时
被丢弃，导出不再包含；中线数据的唯一载体是 `path`。

### 7.9 `src/store/editorReducer.ts`

Phase 2 新增 actions：
- `UPDATE_PATH_POINT`
- `RENAME_PATH_POINT`
- `UPDATE_PATH_SEGMENT`
- `ADD_PATH_SEGMENT`
- `MOVE_PATH_ORDER`
- `replacePath`（绘制中线收笔：整体替换 `track.path`，计入历史，一步 undo）

`DELETE_SELECTED_ENTITY` 扩展支持 path point/segment 删除。history 跟踪所有 path 数据变更，支持 undo/redo。

### 7.10 `src/store/useEditorStore.ts`

不变更 wrap 逻辑。history 分层策略保持：

- 数据变更（包括 path 操作）进入历史栈
- 纯 UI 行为不进入历史栈
- 拖拽通过 beginBatch/endBatch 合并

### 7.11 `src/components/Canvas.tsx`

Phase 2 新增：

- 渲染 path segments 曲线（使用 `buildPathRenderSources` 的输出）
- 可见 SVG path 使用 `pathData`
- 不可见粗路径作为 segment 点击目标
- 若 `pathData` 为空（segment 有错误时），回落为 sample 点圆点显示
- 选中/高亮 path segments
- 拖拽 path points 通过 `moveEntities` 更新位置
- **绘制中线模式**：落点/光标暂定点保存在 Canvas 本地 state（切换工具即清空，
  不进入历史栈）；预览曲线用 `buildPathFromThroughPoints` + 现有渲染管线实时生成；
  该模式下对象/段的 pointer 事件不拦截（冒泡到背景落点）；收笔经
  `onCommitDrawPath` 回调，由 App 调用 spline 构建并 dispatch `replacePath`
- **路径点分层显示与联动**：基于 `classifyPathPoints`——控制柄默认隐藏，选中其
  所属段/所连接头/自身时显示（带接头连线）；拖拽穿越点时 `buildDragEntities`
  把关联控制柄并入拖拽实体（选中集保持不变，避免属性面板误入批量模式）；
  框选跳过控制柄

### 7.12 `src/components/PropertyPanel.tsx`

Phase 2 新增：

- **path point 编辑**：点 id（可重命名）、x/y/z
- **path segment 编辑**：
  - type 下拉（line/arc/bezier）
  - point_ids 逗号分隔文本编辑
  - 上移/下移按钮（调整 order 位置）
  - 删除 segment 按钮
  - 显示开/闭状态

### 7.13 `src/components/ErrorPanel.tsx`

已扩展以显示 path 校验错误。点击 path 相关错误可定位到对应的 path point 或 path segment。

### 7.14 `src/domain/spline.ts`（绘制中线核心）

纯函数模块，"绘制中线 [4]"工具与（未来的）锥桶草稿生成器共用的数学核心：

- `buildPathFromThroughPoints(throughPoints, closed): TrackPath` — 由穿越点序列
  生成 path：均匀 Catmull-Rom（张力 0.5）求各接头切线，闭式转换为三次 bezier 链
  （每跨 `[P_i, P_i+m_i/3, P_{i+1}−m_{i+1}/3, P_{i+1}]`），接头 **G1 由构造保证**；
- `extractThroughPoints(path)` — 逆向入口（"重新平滑"命令）：抽取接头位置与
  line 跨标记。**注意有损**：CR→bezier 精确，反向只保留接头，手调过的控制柄
  会被丢弃；path 含 arc 段时抛错拒绝。CR 生成的链往返可逐字节还原；
- `ThroughPoint.lineToNext` 为 true 的跨存为精确 line 段，其两侧接头切线
  自动对齐直线方向；
- 闭环时末段终点复用首点 id（结构性闭环推导），不写 `closed` 字段；
- 生成的 id 采用 `wp_NNN`（穿越点）、`seg_NNN`（段）、`seg_NNN_c1/c2`（bezier 控制柄）。

**smooth/corner 定法（第 3 期契约理解）**：拼接点的平滑性**不存入 track.json**，
由几何推断——接头两侧控制柄共线（容差内）即 smooth，否则 corner。共线性本身
就是 G1 的定义，schema（三端硬契约）保持零改动。

### 7.15 `scripts/generate-project-config.mjs`

editor 与 HAS 工作区的**唯一关联点**（独立性约束：`src/` 内禁止出现指向工作区
的相对路径，一切跨项目获取都经本脚本）。当前职责：

1. 从 `src/has/has_core/schemas/` 单向同步 schema / 曲线规格 / 黄金测试向量
   到 `src/schema/`（副本不得手改）
2. 扫描赛道目录并复制 `*.track.json` 到 `public/project-data/tracks/`
3. 生成 `public/project-config.json`

## 8. 配置机制

### 8.1 默认配置

文件：`public/config/default.json`

提供工具级默认值（appTitle、inputDir、outputDir、defaultTrackId、trackOptions、notes）。

### 8.2 项目配置

文件：`public/project-config.json`

用于覆盖默认配置，注入当前项目的赛道数据来源。

### 8.3 合并方式

在 `src/utils/config.ts` 中完成：先加载默认配置，再加载项目配置，后者覆盖前者。

## 9. 当前能力边界

必须明确认识到以下限制是**有意设计**，不是 bug：

1. 浏览器不能直接按本地路径枚举目录
2. 浏览器不能**未经用户授权**覆盖本地 JSON 文件
3. 所以当前方案是：
   - 通过适配脚本生成 manifest（赛道下拉列表的来源）
   - 通过文件选择器打开（Chrome/Edge 用 File System Access API 并记住文件句柄，
     其余浏览器回退普通 file input）
   - 保存：有句柄时原地写回，否则另存为；不支持 FS API 时降级为下载
   - 导出：始终走浏览器下载
4. 可视化编辑仅覆盖 **xy 平面**；z / roll / pitch / yaw 通过属性面板编辑
5. 编辑器仅接受包含 `path` 字段的 Phase 2 赛道格式；旧格式不在支持范围内
6. 无运行时 JSON Schema 验证；校验由自定义轻量校验器完成
7. 不提供 JSONC 解析支持；所有文件均为标准 JSON
8. segment 渲染使用固定 32 采样点；不可配置
9. 路径闭合不存储；由 order 端点推导

如果未来想做"真正覆盖原文件保存"，需要额外引入：

- File System Access API（但 Firefox 支持弱）
- 或本地桌面壳 / 后端桥接

## 10. 推荐扩展顺序

建议按这个顺序继续做：

1. **Ctrl 反选 / 切换选中状态**
2. **更强校验**
3. **更丰富的导入导出格式**
4. **项目 profile 切换**
5. **命名 / 重编号接口层**
6. **新 segment 类型**（如 hermite、nurbs）

## 11. 未来可添加功能清单

### 11.1 快捷键

- Ctrl 反选 / 切换选中状态
- 更多工具快捷键自定义
- 可配置快捷键映射

### 11.2 批量操作

- 多选后统一平移 / 旋转 / 镜像
- 批量重命名（例如自动编号）
- 批量复制后阵列化分布
- 批量沿路径重排

### 11.3 编辑体验

- 对齐辅助线
- Duplicate 选中对象（独立于复制/粘贴）
- 缩放到全图 / 缩放到选中对象
- 鼠标悬停显示精确坐标
- 旋转时角度吸附（如 15°）
- 暂时禁用吸附的修饰键

### 11.4 画布能力

- 套索选择
- 拖拽时显示实时坐标
- start_pose 专用旋转手柄
- 显示 cone 编号开关
- 显示 / 隐藏 path points 开关
- 图层显隐（起点 / cones / path）
- 旋转中心可视化与可拖动
- path point 编号显示

### 11.5 数据处理

- 自动补全缺失字段
- 自动修正非法值到默认值
- 赛道名称与文件名一致性检查
- cone 名称唯一性检查
- 导出前格式化与排序

### 11.6 导入导出

- 导入 CSV 为 cones
- 导出 CSV
- 只导出 cones / 只导出 path
- 导出简化调试版本 JSON
- 导入其他项目格式后转换为 `*.track.json`

### 11.7 项目适配能力

- 支持多个 project-config 切换
- 在 UI 中切换不同项目 profile
- 更灵活的适配脚本参数
- 自动识别 schema 路径
- 适配脚本附带更多元信息（标签、分组、备注）

### 11.8 可视化增强

- 更明显的起点箭头与朝向角显示
- cone 大小按真实尺寸缩放显示
- 颜色图例
- 背景网格刻度文字
- 测距工具
- 中线预览

### 11.9 适合优先做的功能

如果以"最小改动、最大收益"为标准，建议优先顺序是：

1. **Ctrl 反选 / 切换选中状态**
2. **缩放到全图 / 视图重置**
3. **显示 / 隐藏 path points**
4. **更强 JSON 校验**
5. **命名 / 重编号接口层**
6. **新 segment 类型接入**

## 12. 本地开发命令

```bash
cd tools/track-editor
npm install
npm run generate:project-config
npm run dev
```

构建验证：

```bash
npm run build
```

## 13. 修改后必须同步更新文档（强制）

这是本工具的硬规则：

### 13.1 必须更新 `docs/USAGE.md` 的场景

- 用户操作流程变化
- 按钮或工具栏语义变化
- 导入导出方式变化
- 交互方式变化
- 浏览器支持说明变化
- 路径模型结构变化

### 13.2 必须更新 `docs/DEVELOPMENT.md` 的场景

- 目录结构变化
- store / reducer 结构变化
- 配置格式变化
- 脚本行为变化
- 新增核心模块
- 扩展原则变化
- Segment 注册表或几何算法变化
- Schema 文件变化

### 13.3 必须更新 `README.md` 的场景

- 文档入口变化
- 项目定位变化
- 维护规则变化
- 快速开始命令变化
- 能力边界变化

### 13.4 实际执行要求

每次功能修改完成后，开发者或 agent 必须自查：

```text
这次改动是否影响：
1. 用户怎么使用？
2. 下一个开发者怎么接着改？
3. 工具和项目如何绑定？
```

只要任一答案是"会影响"，对应文档就必须同步更新。
