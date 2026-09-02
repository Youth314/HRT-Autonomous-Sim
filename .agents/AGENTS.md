# AGENTS.md —— .agents/ 工作区使用说明

**整体约定（协作规范、项目知识、写作约定）见根目录 [`AGENTS.md`](../AGENTS.md)**。
本文件只说明 `.agents/` 这个目录本身怎么用。

## 这个目录是什么

`.agents/` 是仓库的 **agent 工作区**，集中存放 agent 相关的文档、工具、脚本与 skill，
避免散落在仓库各处。所有 AI 协作代理（Claude Code、Codex 等）在工作时把
agent 相关内容放这里，而不是仓库其他位置。

## 目录结构

```text
.agents/
├── AGENTS.md      # 本文件：工作区使用说明
├── docs/          # 统一文档归档区（全仓库深度文档）
│   ├── README.md  # 文档索引（新增文档必须先在此登记）
│   ├── guides/    # 操作指南（怎么做）
│   ├── design/    # 设计决策记录（为什么）
│   ├── topics/    # 包内专题（架构说明、工具文档、包综述）
│   └── archives/  # 历史归档（已完成/已暂停项目的设计知识）
├── tools/         # agent 自用的工具（预留）
├── scripts/       # agent 自用的脚本（预留）
└── skills/        # agent skill 定义（预留）
```

## 使用规则

- **文档归档**：仓库所有 md 文档（除根目录 README/README-DEV、随代码分发的包内 README）
  统一放 `docs/`，按分类归位；新增文档先在 `docs/README.md` 索引登记。
- **写作约定**：文档写作遵守根目录 AGENTS.md 第三部分的规则——**禁止历史记录**
  （踩坑记录除外且只记有用部分），只描述当前状态与使用方式。
- **工具/脚本/skill**：agent 新增的工具、脚本、skill 放对应子目录，不要散落仓库。
- **入口指针**：根目录 `AGENTS.md`、`.codex/AGENTS.md`、`CLAUDE.md` 只保留指向本工作区
  或根 AGENTS.md 的指针，不重复承载内容。

## git 可见性

`.agents/` 与根 `AGENTS.md` 已由 `.gitignore` 放行（白名单模式需显式列出），随仓库分发。