# 主要文件结构
以 `hps_rqt_launch` 包为例，主要文件结构如下：
```
hps_rqt_launch/
├── config/
│   └── start.yaml            # GUI 默认按键设置文件
├── hps_rqt_launch/
│   ├── __init__.py
│   ├── hps_rqt_launch_plugin.py    # rqt 插件主类（组装 UI、启动/停止仿真）
│   ├── config_specs.py             # 配置项注册表（WidgetSpec/TopicSpec，纯数据）
│   ├── config_controller.py        # 配置侧 mixin：配置读写 / 赛道映射 / QSettings
│   ├── control_panel.py            # 控制侧 mixin：命令发布 / 滑条同步 / 车辆状态
│   ├── ui_style.py                 # 表现层：状态 → 文本 + QSS state 属性的映射
│   ├── tools/
│   │   └── ui2py.py         # 将 .ui 文件转换为 Python 代码的脚本
│   └── ui/     # 由 .ui 文件生成的 UI 代码（构建产物，勿手改）
│       ├── __init__.py
│       └── hps_launch_ui.py
└── resource/   # 资源文件夹
    ├── hps_launch.ui        # 界面布局（开发期输入，Qt Designer 编辑）
    ├── hps_style.qss        # 全局主题样式（运行时加载，见下）
    └── hps_rqt_launch       # 资源标记文件，不要删除
```
之后要添加新的 GUI 界面，可以以这个文件结构为模板创建新的 ROS2 软件包，保持代码的规范性和可维护性。

# 样式与生成物约定

- **`ui/*_ui.py` 是构建产物**：由 `tools/ui2py.py`（pyuic）从 `resource/*.ui` 生成，文件头带 "Do not edit" 警告。**永远改 `.ui`，产物不手改**；`hps build`（或 `hps build hps_rqt_launch`）会自动运行 ui2py 再生，手动改 `.ui` 后也可以单独执行 `python3 tools/ui2py.py`。
- **主题 = 基底 + 覆盖层**，插件 `_load_style_sheet()` 按"基底 + 覆盖层"顺序拼接后应用到根 widget：
  - **基底 = [qdarkstyle](https://github.com/ColinDuquesnoy/QDarkStyleSheet) light 主题**（pip 依赖，覆盖全部控件的完整样式）。安装：`pip install qdarkstyle`；缺失时插件退化为仅覆盖层并打印警告。许可证：MIT（图标 CC-BY）。
  - **覆盖层 = `resource/hps_style.qss`**：只保留项目特有规则（英雄按钮功能色、`SimStatusLabel` 动态状态色、赛道预览底色）。改样式编辑本文件即可，**无需重新生成**；`setup.py` 已将其安装到 `share/hps_rqt_launch/resource/`。
- **动态状态色**：`ui_style.py` 集中管理"状态 →（显示文本, QSS `state` 属性）"映射；颜色本体定义在 `hps_style.qss` 的 `QLabel#X[state="..."]` 规则里。后端逻辑只声明状态键（如 `apply_sim_status(label, 'running')`），不出现样式字面量。
- **整体缩放**：`hps run` 设置 `QT_FONT_DPI=96`（把字体归一到 96dpi，修复高分屏字体大/控件小的比例失衡）+ `QT_SCALE_FACTOR`（默认 2，控制整体大小）。整体调大调小用 `HPS_UI_SCALE` 覆盖（如 `HPS_UI_SCALE=1.5`、`HPS_UI_SCALE=2.5`），**不要用 QSS 逐个 px 硬调控件尺寸**——px 覆盖不随缩放、还会撑乱布局（曾导致 toolbox 边框压字）。

# 如何拓展
## 拓展 GUI 功能
1. **修改 UI 文件**: 使用 Qt Designer 修改 `resource/hps_launch.ui`，添加或修改界面组件。如果要添加新的 GUI，请在 `resource/` 目录下创建新的 .ui 文件，并修改 `hps_rqt_launch/hps_rqt_launch_plugin.py`。
2. **生成 Python 代码**: 使用 `tools/ui2py.py` 脚本将修改后的 .ui 文件转换为 Python 代码，生成在 `hps_rqt_launch/ui/` 下。**生成的 `*_ui.py` 勿手改。**（`hps build` / `hps build hps_rqt_launch` 会自动执行此步。）
3. **调整样式**: 编辑覆盖层 `resource/hps_style.qss`（无需重新生成）；需要运行时切换颜色的控件，在 `ui_style.py` 增加状态映射，并在 `hps_style.qss` 补一条 `[state=...]` 规则。涉及全控件基础样式（滚动条/菜单等）时，优先调整 qdarkstyle 基底而非手写。
4. **实现后端逻辑**: 在 `hps_rqt_launch_plugin.py`（或对应的 mixin 模块）中实现新的功能逻辑。
