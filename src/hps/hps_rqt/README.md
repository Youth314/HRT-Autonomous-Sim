# 主要文件结构
以 `hps_rqt_launch` 包为例，主要文件结构如下：
```
hps_rqt_launch/
├── config/
│   └── start.yaml  # GUI 默认按键设置文件
├── hps_rqt_launch/
│   ├── __init__.py
│   ├── hps_rqt_launch_plugin.py    # rqt 插件主类
|   ├── tools/
|   |   └── ui2py.py         # 用于将 .ui 文件转换为 Python 代码的脚本
│   └── ui/     # 由 .ui 文件生成的 UI 代码放在这里
│       ├── __init__.py
│       └── hps_rqt_launch_ui.py
└── resource/   # 资源文件夹，.ui 文件放在这里
    ├── hps_rqt_launch.ui
    └── hps_rqt_launch              # 资源标记文件，不要删除
```
之后要添加新的 GUI 界面，可以以这个文件结构为模板创建新的 ROS2 软件包，保持代码的规范性和可维护性。

# 如何拓展
## 拓展 GUI 功能
1. **修改 UI 文件**: 使用 Qt Designer 修改 `resource/launcher.ui` 文件，添加或修改界面组件。如果要添加新的 GUI ，请也在 `resource/` 目录下创建新的 .ui 文件，并修改对应的 hps_rqt_launch/hps_rqt_launch_plugin.py 文件。
2. **生成 Python 代码**: 使用 `tools/ui2py.py` 脚本将修改后的 .ui 文件转换为 Python 代码，生成在 `hps_rqt_launch/ui/hps_rqt_launch_ui.py`。
3. **实现后端逻辑**: 在 `hps_rqt_launch/hps_rqt_launch_plugin.py` 中实现新的功能逻辑.
