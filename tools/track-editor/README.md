# Track Editor

本工具是一个独立于 HAS 主工程的本地 Web 赛道编辑器，用于编辑 `*.track.json` 赛道文件。

## 文档导航

- `README.md`：总览、文档入口、维护规则
- `.agents/docs/topics/track-editor-usage.md`：用户使用文档
- `.agents/docs/topics/track-editor-development.md`：开发文档、结构说明、扩展约定
- `.agents/docs/topics/track-editor-api.md`：领域接口文档，供算法/脚本/外部调用参考

## 设计目标

- **尽量少依赖**：仅 React / ReactDOM 作为运行时依赖。
- **增量式扩展**：基础版先打通"打开 -> 编辑 -> 导出"流程，后续功能只做增量修改。
- **配置驱动**：工具本身不硬编码项目路径，通过项目适配配置绑定工作区。
- **单一契约源**：`*.track.json` 的 schema 与曲线数学规格以 HAS 工作区的
  `src/has/has_core/schemas/` 为唯一权威源，editor 仅持有适配脚本单向同步的
  只读副本（`src/schema/`，不得手改）。
- **跨浏览器可用**：打开/导出走标准文件选择与浏览器下载，全浏览器可用；
  Chrome/Edge 下额外提供基于 File System Access API 的原地保存（写回原文件）。

## 快速开始

```bash
cd tools/track-editor
npm install
npm run generate:project-config
npm run dev
```

打开浏览器访问 `http://localhost:5173`。

更完整的使用说明见：`.agents/docs/topics/track-editor-usage.md`

## 文档维护规则（强制）

**每次修改本工具时，必须同步检查并更新相关文档。**

最低要求如下：

1. **改动用户可见行为** → 更新 `.agents/docs/topics/track-editor-usage.md`
2. **改动代码结构、状态模型、配置格式、脚本** → 更新 `.agents/docs/topics/track-editor-development.md`
3. **改动文档入口、维护约定、整体定位** → 更新 `README.md`

如果一次改动同时影响使用方式和开发结构，以上文档需要**一起更新**，不能只改一份。

## 项目适配脚本

```bash
npm run generate:project-config
```

该脚本会：

1. 从 `src/has/has_core/schemas/` 单向同步 schema / 曲线规格 / 黄金测试向量
   到 `src/schema/`（同步副本，**不得手改**）
2. 扫描指定目录下的 `*.track.json` 文件（默认 `src/has/has_description/tracks/default/`）
3. 复制赛道文件到 `public/project-data/tracks/`
4. 生成 `public/project-config.json`

如果项目目录不同，可以传入参数：

```bash
node scripts/generate-project-config.mjs /path/to/inputDir /path/to/outputDir
```

## 当前能力边界

### Phase 2 路径编辑

- 支持 `path.points`（路径点字典）、`path.segments`（路径段字典）、`path.order`（段顺序数组）
- 段类型：**line**（2 点）、**arc**（3 点外接圆）、**bezier**（2+ 点 De Casteljau 采样）
- **绘制中线工具 [4]**：沿赛道连续点击穿越点，Catmull-Rom → bezier 链实时预览，
  接头 G1 连续由构造保证；Shift 落点为精确直线段，点击首点闭环
- **路径点分层编辑**：bezier 控制柄默认隐藏（选中相关对象时显示并带连线），
  拖拽穿越点时控制柄联动平移——手感等同拖拽样条必过点；"重新平滑中线"可按
  Catmull-Rom 重算全部控制柄
- 画布上渲染曲线路径（line/arc/bezier），可点击选中 segment
- 拖拽 path points 实时更新关联 segment 的曲线
- 属性面板编辑 segment 的 type 和 point_ids，调整 order 位置
- 路径闭合性由 order 端点推导，**不存储** `closed` 字段
- 实时校验：point 引用完整性、相邻段连通性、点数类型匹配、order 唯一性

### 通用编辑

- 可视化编辑仅覆盖 **xy 平面**；其余字段（z / roll / pitch / yaw）在右侧属性面板修改
- 支持框选多对象、批量拖拽、批量删除、批量属性编辑（同类型对象）
- 支持复制/粘贴对象组（cones / path points / path segments）
- 支持选中组旋转（属性面板 + 画布旋转手柄）
- 支持撤销/重做（history 上限 100，拖拽按批次合并）
- 网格吸附可配置，框选过滤可选对象类型

### 格式与存储

- 输出目录只是**导出提示**，不是自动写盘位置
- 保存：Chrome/Edge 支持原地写回打开的文件（File System Access API），
  其余浏览器及"导出 JSON"走浏览器下载
- 下拉赛道列表来自项目适配配置，而不是浏览器直接扫描本地目录
- 不接受缺少 `path` 字段的旧版赛道格式；编辑器仅处理 Phase 2 的 `path` 格式
- 旧文件中的 `mid_points`（已废弃字段）在加载时被丢弃，导出不再包含；中线唯一载体是 `path`
- 不提供 JSONC（带注释 JSON）解析支持；所有文件须为标准 JSON
- 无运行时 JSON Schema 验证；校验由自定义轻量校验器完成

### 不包含

- 自动化测试套件（本工具当前无自动化测试）
- 免授权的自动写盘（原地保存也需用户通过系统对话框显式授权文件）
- 旧版赛道文件的加载/转换

## 后续可扩展项

- 新 segment 类型（hermite、nurbs 等曲线）
- 可配置的段采样精度
- 路径点自动编号 / 批量重命名
- 导入导出 CSV / 其他赛道格式
- 项目 profile 切换（多项目适配）
- 更强的 JSON Schema 运行时校验
- 图层显隐控制（cones / path / start_pose 独立显隐）
