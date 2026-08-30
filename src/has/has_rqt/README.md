# 主要文件结构
以 `has_rqt_launch` 包为例，主要文件结构如下：
```
has_rqt_launch/
├── config/
│   └── start.yaml            # GUI 默认按键设置文件
├── has_rqt_launch/
│   ├── __init__.py
│   ├── has_rqt_launch_plugin.py    # rqt 插件主类（组装 UI、启动/停止/暂停仿真）
│   ├── config_specs.py             # 配置项注册表（WidgetSpec/TopicSpec，纯数据）
│   ├── config_controller.py        # 配置侧 mixin：配置读写 / 赛道映射 / QSettings
│   ├── control_panel.py            # 控制侧 mixin：命令发布 / 滑条同步 / 车辆状态
│   ├── ui_style.py                 # 表现层：状态 → 文本 + QSS state 属性的映射
│   ├── tools/
│   │   └── ui2py.py         # 将 .ui 文件转换为 Python 代码的脚本
│   └── ui/     # 由 .ui 文件生成的 UI 代码（构建产物，勿手改）
│       ├── __init__.py
│       └── has_launch_ui.py
└── resource/   # 资源文件夹
    ├── has_launch.ui        # 界面布局（开发期输入，Qt Designer 编辑）
    └── has_rqt_launch       # 资源标记文件，不要删除
```
之后要添加新的 GUI 界面，可以以这个文件结构为模板创建新的 ROS2 软件包，保持代码的规范性和可维护性。

# 样式与生成物约定

- **`ui/*_ui.py` 是构建产物**：由 `tools/ui2py.py`（pyuic）从 `resource/*.ui` 生成，文件头带 "Do not edit" 警告。**永远改 `.ui`，产物不手改**；`has build`（或 `has build has_rqt_launch`）会自动运行 ui2py 再生，手动改 `.ui` 后也可以单独执行 `python3 tools/ui2py.py`。
- **主题 = [BreezeStyleSheets](https://github.com/Alexhuszagh/BreezeStyleSheets)（dark-blue 默认）**：编译资源已 vendor 在 `has_rqt_launch/vendor/`（含 LICENSE.breeze.md MIT / LICENSE.material-ui.txt 图标 Apache），插件 `_load_style_sheet()` 运行时注册资源并从 `:/<theme>/stylesheet.qss` 读取，应用到整个 QApplication。**无需 pip 依赖**。主题变体（dark / light / dark-blue / dark-cyan / light-blue 等）用 `HAS_THEME` 环境变量切换（如 `HAS_THEME=light has run`）。不叠加项目自定义覆盖层。
- **动态状态色**：`ui_style.py` 集中管理"状态 →（显示文本, QSS `state` 属性）"映射，后端逻辑只声明状态键（如 `apply_sim_status(group_box, 'running')`），不出现样式字面量。仿真运行状态显示在启动面板组框（`LaunchGroupBox`）的标题上。

# 如何拓展
## 拓展 GUI 功能
1. **修改 UI 文件**: 使用 Qt Designer 修改 `resource/has_launch.ui`，添加或修改界面组件。如果要添加新的 GUI，请在 `resource/` 目录下创建新的 .ui 文件，并修改 `has_rqt_launch/has_rqt_launch_plugin.py`。
2. **生成 Python 代码**: 使用 `tools/ui2py.py` 脚本将修改后的 .ui 文件转换为 Python 代码，生成在 `has_rqt_launch/ui/` 下。**生成的 `*_ui.py` 勿手改。**（`has build` / `has build has_rqt_launch` 会自动执行此步。）
3. **调整样式**: 主题由 Breeze 提供，变体用 `HAS_THEME` 切换（默认 dark-blue）。如需项目级定制，可后续在 `resource/` 新增覆盖层并在 `_load_style_sheet()` 拼接。
4. **实现后端逻辑**: 在 `has_rqt_launch_plugin.py`（或对应的 mixin 模块）中实现新的功能逻辑。
