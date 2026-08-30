# Track Editor 使用文档

## 1. 工具定位

Track Editor 是一个本地 Web 工具，用于可视化编辑 HAS 风格的 `*.track.json` 文件。

当前重点是：

- 打开已有赛道
- 新建空白赛道
- 在 xy 平面拖拽编辑起点、cones、path points
- 编辑 path segments（line / arc / bezier）及其 point_ids
- 管理 segment order
- 在右侧属性面板编辑所有字段
- 通过浏览器下载导出 JSON
- 实时校验并显示校验错误

## 2. 启动方式

```bash
cd tools/track-editor
npm install
npm run generate:project-config
npm run dev
```

然后打开浏览器：

```text
http://localhost:5173
```

## 3. 生成项目适配配置

默认命令：

```bash
npm run generate:project-config
```

它会读取项目中的赛道目录，并生成供编辑器使用的静态清单；同时从
`src/has/has_core/schemas/` 同步 schema 与曲线规格的只读副本到 `src/schema/`
（供开发参考，不影响使用流程，勿手改）。

如果你的赛道目录或导出提示目录不同，可以直接运行：

```bash
node scripts/generate-project-config.mjs /path/to/inputDir /path/to/outputDir
```

## 4. Phase 2 路径模型概述

Phase 2 使用 `path` 顶层字段组织路径数据。赛道文件顶层包含：

- `track_name` — 赛道名称
- `start_pose` — 起点位姿
- `cones` — 锥桶数组
- `end_point` — 可选的终点坐标（辅助字段）
- `path` — 路径数据，包含三个子部分：
  - `path.points` — 路径点字典（keyed by id → `{ x, y, z? }`）
  - `path.segments` — 路径段字典（keyed by id → `{ type, point_ids }`）
  - `path.order` — 路径段排列顺序（segment id 数组）

### 4.1 路径点（path points）

- 每个 path point 有唯一 id（如 `start`、`line_end`、`arc_mid`）
- 坐标：`x`、`y` 为必填，`z` 为可选
- 在画布上可拖拽移动，移动后引用它的 segment 会实时重绘

画布按**角色**区分显示两类路径点（角色由结构自动推断，不存额外字段）：

- **穿越点（接头）**：段的首尾端点，曲线必经之处。正常显示；**拖拽穿越点时其相邻
  bezier 控制柄自动跟随平移**，曲线整体平滑变形——手感等同拖拽样条的必过点
- **控制柄**：只出现在 bezier 段中间位置的点（曲线不经过它们）。**默认隐藏**，
  选中其所属段 / 所连穿越点 / 其自身时才显示为小空心点，并画出"穿越点→控制柄"
  连线；不参与框选

### 4.2 路径段（path segments）

支持三种 segment 类型：

| 类型   | 最少/最多点数 | 说明                       | 画布渲染算法              |
|--------|--------------|---------------------------|--------------------------|
| line   | 2 / 2       | 线段，连接两个点             | 直接直线                  |
| arc    | 3 / 3       | 过三点的圆弧                 | 外接圆采样（32 点）       |
| bezier | 2+ / 无上限  | 贝塞尔曲线，可多个控制点      | De Casteljau 采样（32 点）|

每个 segment 通过 `point_ids` 数组引用 path points。例如：

```json
{
  "type": "arc",
  "point_ids": ["line_end", "arc_mid", "arc_end"]
}
```

### 4.3 路径顺序（path.order）

- 一个有序的 segment id 数组，决定路径的前进方向
- 相邻 segment 必须首尾相连：前一个的 `end` 点必须等于后一个的 `start` 点
- 路径闭合性由顺序中首尾 segment 的端点拓扑推导，**不存储** `closed` 字段
- 可在属性面板中上下移动 segment 在 order 中的位置

## 5. 界面说明

### 5.1 顶部工具栏

- **新建**：创建一个空白赛道（包含默认 line segment）
- **打开 JSON**：读取本地 `*.track.json`（也兼容 `.json`）。Chrome/Edge 走系统文件选择器
  并记住文件句柄（供"保存"写回）；Firefox 等浏览器自动回退为普通文件选择框
- **保存**：Chrome/Edge 下直接写回打开的原文件（首次或无句柄时弹"另存为"）；
  浏览器不支持时自动转为下载导出
- **导出 JSON**：将当前赛道以浏览器下载方式导出（全浏览器可用）
- **撤销 / 重做**：回退或恢复最近的赛道编辑操作
- **复制选中 / 粘贴**：复制当前选中对象组，并在粘贴时自动生成带轻微偏移的新对象组
- **选择 [1] / 点按加 Cone [2] / 点按加 Path Point [3] / 绘制中线 [4]**：切换操作模式
- **新增 Cone / 新增 Path Point / 新增 Line/Arc/Bezier Segment**：直接在数据中追加对象
  （三种 segment 类型各有独立按钮）
- **删除选中**：删除当前选中的对象
- **框选过滤**：可切换为 "全部 / 仅 cone / 仅 path_point / 仅 path_segment"，影响左键框选能选中的对象类型
- **高级设置**（折叠区）：
  - **网格吸附**：默认关闭；勾选后拖拽和点按新增按步长吸附
  - **网格大小**：控制吸附步长，单位是世界坐标单位
  - **显示 Cone 名称**：控制画布上 cone 标签是否显示，不影响底层数据

### 5.2 左侧面板

#### 赛道选择

- 使用 **combobox** 输入或选择赛道 id
- 工具启动时会自动加载一条默认赛道，但输入框默认保持为空，方便直接展开查看全部候选项
- 点击 **加载选中赛道** 加载适配清单中的赛道
- 点击 **从本地文件打开** 读取任意 JSON

#### 校验结果（ErrorPanel）

- 显示当前 JSON 的校验结果
- 点击某条错误，会切换到对应对象（如果能定位）
- 错误类型包括：
  - 缺少必填字段（path、path.points、path.segments、path.order）
  - segment type 非法
  - segment 点数量不符（如 line 不是 2 个点）
  - point_ids 引用了不存在的 path point
  - path.order 中引用了不存在的 segment
  - path.order 重复引用同一 segment
  - 相邻 segment 不连通
  - 存在 `closed` 字段（禁止存储）

### 5.3 中间画布

- 显示 `start_pose`、`cones`、`path points`、`path segments`（line/arc/bezier 曲线）
- 支持缩放、平移、拖拽修改 xy
- 起点包含方向箭头，表示 `yaw`
- path segments 以曲线形式渲染：line 为直线，arc 为圆弧，bezier 为贝塞尔曲线
- segment 的点击目标为不可见的粗描边路径，便于选中

### 5.4 右侧属性面板

根据当前选中对象显示对应字段：

- **整体 / 起点**：`track_name`、`start_pose.*`（`end_point` 暂无编辑 UI，需直接改 JSON）；
  整体视图含 **重新平滑中线** 按钮——按当前穿越点位置以 Catmull-Rom 重算全部
  bezier 控制柄（手调过的控制柄会被覆盖，可 undo；path 含 arc 段时不可用）
- **cone**：`name/color/size/x/y/z/roll/pitch/yaw`
- **path_point**：`id`（可重命名）、`x/y/z`
- **path_segment**：
  - `type`（line / arc / bezier）
  - `point_ids`（逗号分隔的 id 列表，可编辑）
  - 在 path.order 中的位置（移到最前 / 前移 / 后移 / 移到最后）
  - 删除 Segment 按钮

## 6. 基本操作流程

### 6.1 编辑已有赛道

1. 启动工具
2. 在左侧 combobox 里选择赛道
3. 点击 **加载选中赛道**
4. 在画布中拖拽修改 cones 和 path points 的 xy
5. 点击 path segment 查看/编辑其 point_ids 和 type
6. 在右侧属性面板补充修改其他字段
7. 点击 **导出 JSON**

### 6.2 打开本地文件编辑

1. 点击 **打开 JSON**
2. 选择本地赛道文件
3. 编辑内容
4. 点击 **导出 JSON**

### 6.3 新建空白赛道

1. 点击 **新建**（生成包含一个默认 line segment 的空白赛道）
2. 修改 `track_name` 与 `start_pose`
3. 添加 path points 和 segments
4. 添加 cones
5. 导出 JSON

### 6.4 绘制中线（推荐方式）

用 **绘制中线 [4]** 工具沿赛道中线"一路点点"即可生成整条光滑曲线：

1. 切换到 **绘制中线 [4]**，沿行驶方向依次点击穿越点（曲线严格经过每个点）
2. 画布实时预览橙色虚线曲线（含跟随光标的暂定段）
3. **Shift + 点击**：该点与上一点之间存为**精确直线段**（适合 acceleration、大直道），
   直线两端接头的切线自动对齐直线方向，依然平滑
4. 结束方式：
   - **Enter**：完成开环
   - **点击首点**（首点会显示大圆圈提示）：完成闭环
   - **Backspace**：撤销上一个落点；**Esc**：取消整次绘制
5. 落笔后生成首尾相接的 bezier/line 段链写入 `path`，接头切线连续（G1）由
   Catmull-Rom 构造保证；整次绘制是一步 undo 可撤销的原子操作

注意：`path.order` 必须是单链，绘制完成会**替换**当前 path（已有多段时弹确认框）。

### 6.5 手动创建路径段

1. 切换到 **点按加 Path Point [3]** 模式，在画布上点击添加路径点
2. 点击对应类型的 **新增 Line/Arc/Bezier Segment** 按钮
   - 已选中若干 path point 时，新 segment 引用这些点
   - 未选中时，工具会自动创建所需数量的新点
3. 在属性面板中调整 segment 的 `point_ids` 或 `type`
4. 使用属性面板中的位置按钮调整 segment 在 `path.order` 中的位置

### 6.6 路径段创建规则

- **line segment**：必须恰好 2 个 point_ids
- **arc segment**：必须恰好 3 个 point_ids；三点共线时渲染为直线回落并产生 warning
- **bezier segment**：至少 2 个 point_ids
- 相邻 segment 的端点必须连接（前一段的最后一个点须等于下一段的第一个点）
- path.order 中的 id 不得重复，且必须全部存在于 path.segments 中

## 7. 交互说明

### 7.1 画布交互

- **滚轮**：缩放
- **鼠标中键拖拽**：平移视图
- **拖拽对象**：修改其 xy
- **网格吸附**：当顶部勾选项开启时，拖拽和点按新增会按当前"网格大小"进行吸附
- **鼠标左键框选**：在选择模式下，从空白处拖出矩形框可以一次选中多个对象
- **Shift 增量框选**：按住 `Shift` 再框选，会保留已有选择，并把新框到的对象追加进去
- **批量拖动**：框选后，拖动任一已选对象会整体移动选中组
- **批量删除**：框选后按删除按钮或 `Delete / Backspace` 可一次删除所有选中对象
- **批量属性修改**：当多选对象属于同一类时，右侧属性面板会显示批量编辑表单
- **复制粘贴对象组**：单选或多选 cone / path_point / path_segment 后，可复制并粘贴为新对象组
- **旋钮式旋转**：选中对象组后，画布上会出现包围框和旋转手柄，拖动手柄即可像绘图软件一样旋转整组
- **选中组旋转**：多选后可在右侧属性面板输入角度，对整组对象做旋转

### 7.2 工具模式

- **选择**：选中对象、框选多个对象并拖拽
- **点按加 Cone**：点击画布空白位置新增 cone
- **点按加 Path Point**：点击画布空白位置新增 path point
- **绘制中线**：连续点击穿越点生成光滑中线（见 6.4；该模式下点击不选中/拖拽已有对象）

### 7.3 快捷键

- `Ctrl/Cmd + O`：打开本地 JSON
- `Ctrl/Cmd + S`：保存（Chrome/Edge 写回原文件；不支持时转为下载导出）
- `Ctrl/Cmd + Z`：撤销
- `Ctrl/Cmd + Shift + Z`：重做
- `Ctrl/Cmd + Y`：重做（兼容习惯）
- `Ctrl/Cmd + C`：复制当前选中对象组
- `Ctrl/Cmd + V`：粘贴对象组
- `Delete / Backspace`：删除当前选中对象
- `Esc`：切回选择模式
- `Space`：视角回到原点 / 默认视图
- `Shift + 框选`：增量追加到当前选择
- `1 / 2 / 3 / 4`：切换到 选择 / 点按加 Cone / 点按加 Path Point / 绘制中线
- 绘制中线模式内：`Enter` 完成开环、点击首点闭环、`Backspace` 撤点、
  `Shift+点击` 直线跨、`Esc` 取消并回到选择模式

说明：

- 当焦点在输入框、下拉框、文本编辑区时，删除和数字工具切换快捷键不会误触。
- `Ctrl/Cmd` 组合快捷键仍然生效，方便在编辑表单时直接保存或撤销。

## 8. 保存与导出说明

保存有两条通道：

- **保存**（Ctrl/Cmd + S）：基于 File System Access API。Chrome/Edge 下，通过"打开 JSON"
  打开的文件会记住句柄，保存时**直接写回原文件**；没有句柄（新建、从赛道清单加载、
  回退方式打开）时弹"另存为"对话框；浏览器不支持该 API 时自动转为下载导出。
- **导出 JSON**：浏览器下载，全浏览器可用，不覆盖原文件。

浏览器不能按本地路径枚举/读写目录，所以 `outputDir` 只是一个**导出提示配置**，
帮助约定项目目标目录，而不是自动写盘位置。

导出后的 JSON 包含完整的 `path.points`、`path.segments`、`path.order`，不含 `closed` 字段。

旧文件中的 `mid_points` 字段（已废弃的离散中线格式）在加载时即被丢弃，导出的
JSON 也不会再包含它——中线数据的唯一载体是 `path`。

## 9. 当前已知限制

1. 可视化拖拽仅覆盖 **xy 平面**
2. `z/roll/pitch/yaw` 仍通过表单编辑
3. 赛道下拉列表来自适配脚本生成的 manifest
4. 暂不支持复制 `start_pose`；`end_point` 暂无编辑 UI
5. **原地保存仅 Chrome/Edge 可用**（Firefox 无 File System Access API，只能下载导出）
6. 混合选择（cone + path_point 同时存在）时，暂不支持批量属性编辑，但支持整组旋转
7. 当前批量属性编辑范围仍有限：cone 主要支持 `color / size`，path_point 主要支持 `z`
8. 路径闭合性由 order 端点推导，不存储 `closed` 字段；JSON 中出现 `closed` 会触发校验错误
9. 编辑器仅接受包含 `path` 字段的 Phase 2 赛道格式；旧格式不在支持范围内
10. 不提供 JSON Schema 运行时校验（仅自定义轻量校验器）
11. 不提供 JSONC（带注释 JSON）解析支持；所有文件须为标准 JSON
12. 加载含已废弃字段 `mid_points` 的旧文件时，该字段会被静默丢弃（不报错、导出不保留）

## 10. 使用文档维护规则

如果修改了以下任一内容，必须同步更新本文件：

- 按钮名称、工具栏行为
- 编辑流程
- 打开 / 导出方式
- 画布交互方式
- 配置生成命令
- 已知限制
- 路径模型结构（path.points / path.segments / path.order）
