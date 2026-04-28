# Track Editor

本工具是一个独立于 HPS 主工程的本地 Web 赛道编辑器，用于编辑 `*.track.json` 赛道文件。

## 文档导航

- `README.md`：总览、文档入口、维护规则
- `docs/USAGE.md`：用户使用文档
- `docs/DEVELOPMENT.md`：开发文档、结构说明、扩展约定
- `docs/API.md`：领域接口文档，供算法/脚本/外部调用参考

## 设计目标

- **尽量少依赖**：仅 React / ReactDOM 作为运行时依赖。
- **增量式扩展**：基础版先打通“打开 -> 编辑 -> 导出”流程，后续功能只做增量修改。
- **配置驱动**：工具本身不硬编码项目路径，通过项目适配配置绑定工作区。
- **Edge / Firefox 兼容**：不依赖 File System Access API，保存通过浏览器下载完成。

## 快速开始

```bash
cd tools/track-editor
npm install
npm run generate:project-config
npm run dev
```

打开浏览器访问 `http://localhost:5173`。

更完整的使用说明见：`docs/USAGE.md`

## 文档维护规则（强制）

**每次修改本工具时，必须同步检查并更新相关文档。**

最低要求如下：

1. **改动用户可见行为** → 更新 `docs/USAGE.md`
2. **改动代码结构、状态模型、配置格式、脚本** → 更新 `docs/DEVELOPMENT.md`
3. **改动文档入口、维护约定、整体定位** → 更新 `README.md`

如果一次改动同时影响使用方式和开发结构，以上文档需要**一起更新**，不能只改一份。

## 项目适配脚本

```bash
npm run generate:project-config
```

该脚本会：

1. 扫描指定目录下的 `*.track.json` 文件（默认 `src/hps/hps_description/tracks/default/`）
2. 复制赛道文件到 `public/project-data/tracks/`
3. 生成 `public/project-config.json`

如果项目目录不同，可以传入参数：

```bash
node scripts/generate-project-config.mjs /path/to/inputDir /path/to/outputDir
```

## 当前能力边界

- 可视化编辑仅覆盖 **xy 平面**；其余字段在右侧属性面板修改。
- 输出目录目前只是 **导出提示**，浏览器无法直接覆盖本地原文件。
- 下拉赛道列表来自项目适配配置，而不是浏览器直接扫描本地目录。

## 后续可扩展项

- 丰富路径点语义及编辑功能
- 起点方向更丰富的编辑控件
