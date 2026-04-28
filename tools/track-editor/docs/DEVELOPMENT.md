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

- 不在 React 组件里直接写死读取具体项目赛道目录（当前默认适配的是 `src/hps/hps_description/tracks/default`）
- 不依赖浏览器直接访问用户本地目录
- 不把“项目目录结构”写死在界面逻辑里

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

## 3. 当前目录结构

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
│   │   ├── trackApi.ts
│   │   ├── transforms.ts
│   │   └── validators.ts
│   ├── schema/
│   │   └── track.schema.json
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

## 4. 核心模块说明

### 4.1 `src/types/track.ts`

定义核心数据模型：

- `TrackData`
- `Cone`
- `Pose3D`
- `Point3D`
- `ValidationIssue`

如果 JSON 结构变化，**优先先改这里**。

### 4.2 `src/domain/defaults.ts`

用于：

- 创建空白 track
- 创建默认 cone
- 创建默认 mid_point

新增默认字段时，必须同步更新这里。

### 4.3 `src/domain/operations.ts`

这是当前最重要的**领域纯函数层**。

职责：

- 对 `TrackData` 做不可变增删改
- 不依赖 React
- 不依赖 reducer
- 让 UI、算法、外部脚本共享同一套赛道修改逻辑

当前已提供的接口包括：

- `setTrackName(...)`
- `patchStartPose(...)`
- `patchCone(...)`
- `patchMidPoint(...)`
- `addCone(...)`
- `addMidPoint(...)`
- `moveEntities(...)`
- `removeEntities(...)`

如果未来要做批量属性编辑、自动编号、镜像、旋转、路径平滑等功能，优先加在这里。

### 4.4 `src/domain/generators.ts`

这是给“算法式生成赛道”准备的入口。

职责：

- 根据参数直接生成合法的 `TrackData`
- 不依赖 UI
- 不依赖文件系统
- 可被按钮、命令、脚本、自动生成器直接调用

当前已实现的示例生成器：

- `generateStraightTrack(...)`
- `generateCircleTrack(...)`

这说明后续如果你要加：

- slalom
- figure8
- 贝塞尔中线生成赛道
- 根据控制点自动布 cone

都应该优先放进这层，而不是直接写进组件。

### 4.5 `src/domain/trackApi.ts`

这是对外统一导出的接口收口层。

目标：

- 让后续算法或外部调用不必知道内部文件拆分
- 用一个稳定入口获取 defaults / validators / operations / generators

建议未来所有“非 UI”调用优先从这里进入。

示例用法：

```ts
import { trackApi } from './domain/trackApi';

const track = trackApi.generators.generateStraightTrack({
  trackName: 'demo_straight',
  length: 30,
  laneWidth: 3,
  coneSpacing: 3,
});

const next = trackApi.operations.addCone(track, {
  x: 5,
  y: 2,
  color: 'yellow',
}).track;
```

### 4.6 `src/domain/transforms.ts`

这是“几何变换接口层”，用于对整条赛道做纯函数变换。

职责：

- 平移整条赛道
- 围绕某个原点旋转整条赛道
- 围绕某个原点缩放整条赛道
- 按 `x / y` 轴镜像整条赛道

当前已提供接口：

- `translateTrack(...)`
- `rotateTrack(...)`
- `scaleTrack(...)`
- `mirrorTrack(...)`

设计特点：

- 输入输出都是 `TrackData`
- 不依赖 React
- 不依赖文件系统
- 适合被算法、脚本、命令面板、批处理按钮直接调用

重要约定：

- `start_pose`、`cones`、`mid_points` 会一起变换
- `rotateTrack(...)` 会同步调整 `yaw`
- `mirrorTrack(...)` 会同步调整 `yaw`
- `scaleTrack(...)` 只缩放位置，不缩放 cone 的 `size` 字段

推荐组合方式：

```ts
const base = trackApi.generators.generateStraightTrack({
  trackName: 'demo',
  length: 20,
  laneWidth: 3,
  coneSpacing: 2.5,
});

const rotated = trackApi.transforms.rotateTrack(base, {
  angleRad: Math.PI / 4,
});

const moved = trackApi.transforms.translateTrack(rotated, {
  dx: 10,
  dy: -5,
});
```

### 4.7 `src/domain/validators.ts`

当前是**轻量基础校验**，不是完整 JSON Schema 运行时校验。

职责：

- 校验基本字段是否存在
- 校验数字是否合法
- 校验 `color` / `size` 是否落在受支持枚举中
- 输出 `ValidationIssue[]`

如果以后引入更严格校验，也应尽量保持 `ValidationIssue[]` 这层输出不变。

### 4.8 `src/store/editorReducer.ts`

这是当前状态中心。

关键状态：

- `track`
- `selectedIds`
- `activeTool`
- `validationIssues`
- `viewport`
- `trackSelectionInput`

后续扩展建议：

- **Undo / Redo**：在 reducer 外再包一层 history
- **批量修改**：直接复用 `selectedIds: EntityTargetId[]`
- **多工具模式**：继续扩展 `activeTool`

### 4.9 `src/store/useEditorStore.ts`

这里现在不仅负责暴露 store，还负责：

- 将 `editorReducer` 包装成带历史记录的 reducer
- 维护 `past / present / future`
- 暴露 `undo / redo / canUndo / canRedo`

当前策略：

- 只有**会修改赛道数据**的 action 进入历史栈
- 纯 UI 行为（选中、切工具、改提示文案、改 viewport）不进入历史栈
- 历史上限目前是 `100`
- 拖拽移动不会逐帧入栈，而是通过 `beginBatch / endBatch` 合并成一次历史记录
- 复制/粘贴作为数据修改操作会进入历史栈

如果以后要扩展历史机制，优先保持这个分层：

- `editorReducer`：只关心“当前状态如何变化”
- `useEditorStore`：关心“这些变化是否进入历史”

当前拖拽历史策略：

- `Canvas.tsx` 在拖拽开始时调用 `onBeginMoveBatch()`
- 拖拽过程中通过 `dispatchWithoutHistory(...)` 做实时预览
- 拖拽结束时调用 `onEndMoveBatch()`，把整次移动作为一条历史记录提交

这样做的目的：

- 画面仍然保持实时更新
- `Ctrl/Cmd + Z` 会按“整次拖拽”撤销
- 不会出现一次移动要按很多次撤销的现象

快捷键补充：

- `Space` 当前用于把 `viewport` 重置为 `defaultViewport`
- 这是一个纯 UI 操作，不进入历史栈

### 4.10 `src/components/Canvas.tsx`

职责：

- SVG 渲染
- 缩放/平移
- 拖拽修改 xy
- 点按新增 cone / mid_point
- 网格吸附

这里应该只处理：

- 视图逻辑
- 鼠标交互
- 坐标变换

不要把 JSON 文件 I/O 或复杂业务校验塞进这个组件。

当前实现说明：

- 点按新增会经过 `snapPoint(...)`
- 默认吸附步长定义在 `src/utils/geometry.ts` 中的 `DEFAULT_GRID_SNAP_STEP`
- 默认吸附开关为关闭
- 默认网格大小是 **1 个世界单位**
- 是否吸附由 `EditorState.gridSnapEnabled` 控制
- 吸附步长由 `EditorState.gridSnapSize` 控制
- cone 标签显示由 `EditorState.showConeLabels` 控制
- 选择模式下支持框选多个 `cone / mid_point`
- 框选对象受 `EditorState.selectionFilter` 控制
- 按住 `Shift` 框选时，会把新框中的对象与现有选择做并集
- 多选拖动统一走 `updateSelectionPositions`
- 鼠标中键固定用于平移视图，不再依赖单独的“平移工具”按钮
- 当前复制/粘贴使用编辑器内部剪贴板，不依赖系统剪贴板
- 选中组旋转既支持属性面板角度输入，也支持画布上的旋转手柄交互
- 选中组旋转通过 `rotateSelectedGroup` action 接入，底层调用 `domain/operations.ts` 中的 `rotateSelection(...)`

拖拽吸附策略：

- 拖拽开始时记录的是**原始世界坐标**，不先对指针位置做吸附
- 拖拽过程中先计算原始位移 `deltaX / deltaY`
- 开启吸附时，再基于拖拽锚点把位移吸附到网格上
- 多选拖动时，整组对象共用同一个吸附位移，避免相对位置被破坏

旋转手柄策略：

- 选中对象后，画布上会根据包围盒绘制选择框与旋转手柄
- 手柄拖动开始时记录 `baseTrack + selectedIds + origin + startAngle`
- 拖动过程中通过 `rotateSelection(...)` 对快照做预览旋转
- 松手后通过历史批处理把整次旋转合并成一次可撤销操作

如果以后要扩展：

- 可把吸附步长做成配置项
- 可增加“按住某个修饰键临时关闭吸附”
- 可区分主网格吸附和细分网格吸附
- 可继续扩展 Shift 增量选择 / Ctrl 反选 / 批量属性编辑

批量属性编辑说明：

- 纯 cone 多选时，右侧属性面板支持批量修改 `color / size`
- 纯 mid_point 多选时，右侧属性面板支持批量修改 `z`
- 混合选择时，只显示摘要信息，不进入批量属性编辑模式

### 4.11 `src/components/PropertyPanel.tsx`

职责：

- 根据当前选中对象显示对应表单
- 编辑所有非 xy 字段

如果将来支持批量编辑，可以在这里加一层“多选表单模式”，不需要重写画布。

### 4.12 `src/components/TrackSelector.tsx`

这是“combobox + 项目适配配置”入口。

重点：

- 它不直接扫描本地目录
- 它只消费配置里的 `trackOptions`

如果要支持别的项目，只改适配脚本或配置生成方式。

### 4.13 `scripts/generate-project-config.mjs`

这是“附加脚本”的关键。

职责：

1. 扫描项目目录中的赛道 JSON
2. 复制到前端可访问的 `public/project-data/tracks/`
3. 生成 `public/project-config.json`

如果未来：

- 赛道文件不叫 `*.track.json`
- 目录结构变化
- 需要附带更多元信息

优先改这个脚本，而不是改 React 主逻辑。

## 5. 配置机制

### 5.1 默认配置

文件：`public/config/default.json`

提供工具级默认值，例如：

- `appTitle`
- `inputDir`
- `outputDir`
- `defaultTrackId`
- `trackOptions`
- `notes`

### 5.2 项目配置

文件：`public/project-config.json`

用于覆盖默认配置，注入当前项目的赛道数据来源。

### 5.3 合并方式

在 `src/utils/config.ts` 中完成：

- 先加载默认配置
- 再加载项目配置
- 项目配置覆盖默认配置

## 6. 当前能力边界

必须明确认识到以下限制是**有意设计**，不是 bug：

1. 浏览器不能直接按本地路径枚举目录
2. 浏览器不能无权限覆盖用户原始 JSON 文件
3. 所以当前方案只能：
   - 通过适配脚本生成 manifest
   - 通过文件选择器打开
   - 通过浏览器下载导出

如果未来想做“真正覆盖原文件保存”，需要额外引入：

- File System Access API（但 Firefox 支持弱）
- 或本地桌面壳 / 后端桥接

## 7. 推荐扩展顺序

建议按这个顺序继续做，而不是同时铺太多功能：

1. **Ctrl 反选 / 切换选中状态**
2. **更强校验**
3. **更丰富的导入导出格式**
4. **项目 profile 切换**
5. **命名 / 重编号接口层**

## 8. 未来可添加功能清单

下面这份清单按主题分组，后续开发时建议优先做“低耦合、高收益”的项。

### 8.1 快捷键

- `Ctrl` 反选 / 切换选中状态
- 更多工具快捷键自定义
- 可配置快捷键映射

### 8.2 批量操作

- 多选后统一平移 / 旋转 / 镜像
- 批量重命名（例如自动编号）
- 批量复制后阵列化分布
- 批量沿路径重排

### 8.3 编辑体验

- 对齐辅助线
- Duplicate 选中对象（独立于复制/粘贴）
- 缩放到全图 / 缩放到选中对象
- 鼠标悬停显示精确坐标
- 旋转时角度吸附（如 15°）
- 暂时禁用吸附的修饰键

### 8.4 画布能力

- 套索选择
- 拖拽时显示实时坐标
- start_pose 专用旋转手柄
- 显示 cone 编号开关
- 显示 / 隐藏 mid_points 开关
- 图层显隐（起点 / cones / mid_points）
- 旋转中心可视化与可拖动

### 8.5 数据处理

- 自动补全缺失字段
- 自动修正非法值到默认值
- JSON Schema 严格校验
- 赛道名称与文件名一致性检查
- cone 名称唯一性检查
- 导出前格式化与排序

### 8.6 导入导出

- 导入 CSV 为 cones
- 导出 CSV
- 只导出 cones / 只导出 mid_points
- 导出简化调试版本 JSON
- 导入其他项目格式后转换为 `*.track.json`

### 8.7 项目适配能力

- 支持多个 project-config 切换
- 在 UI 中切换不同项目 profile
- 更灵活的适配脚本参数
- 自动识别 schema 路径
- 适配脚本附带更多元信息（标签、分组、备注）

### 8.8 可视化增强

- 更明显的起点箭头与朝向角显示
- cone 大小按真实尺寸缩放显示
- 颜色图例
- 背景网格刻度文字
- 测距工具
- 中线预览

### 8.9 适合优先做的功能

如果以“最小改动、最大收益”为标准，建议优先顺序是：

1. **Ctrl 反选 / 切换选中状态**
2. **缩放到全图 / 视图重置**
3. **显示 / 隐藏 mid_points**
4. **更强 JSON 校验**
5. **命名 / 重编号接口层**

## 9. 本地开发命令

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

## 10. 修改后必须同步更新文档（强制）

这是本工具的硬规则：

### 10.1 必须更新 `docs/USAGE.md` 的场景

- 用户操作流程变化
- 按钮或工具栏语义变化
- 导入导出方式变化
- 交互方式变化
- 浏览器支持说明变化

### 10.2 必须更新 `docs/DEVELOPMENT.md` 的场景

- 目录结构变化
- store / reducer 结构变化
- 配置格式变化
- 脚本行为变化
- 新增核心模块
- 扩展原则变化

### 10.3 必须更新 `README.md` 的场景

- 文档入口变化
- 项目定位变化
- 维护规则变化
- 快速开始命令变化

### 10.4 实际执行要求

每次功能修改完成后，开发者或 agent 必须自查：

```text
这次改动是否影响：
1. 用户怎么使用？
2. 下一个开发者怎么接着改？
3. 工具和项目如何绑定？
```

只要任一答案是“会影响”，对应文档就必须同步更新。
