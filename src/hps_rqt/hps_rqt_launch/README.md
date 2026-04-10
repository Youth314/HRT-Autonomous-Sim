# psl_gui

### ***这个软件包主要实现了 HRT Perception Sim 的启动 GUI，基于 rqt 实现***


## 依赖项

- **ROS2**: 需要 ROS2 Humble
- **Python 3**: Python 3.8+
- **rqt_gui**: RQT 框架
- **rqt_gui_py**: RQT Python 绑定
- **PyQt5**: Qt Python 绑定
- **python_qt_binding**: ROS 的 Qt 绑定包

## 主要文件结构

```
hps_rqt_launch/
├── config/
│   └── config.yaml  # GUI 默认按键设置文件
├── launch/
│   └── hps_rqt_launch.launch.py    # 启动文件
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

## 如何拓展
### 拓展 GUI 功能
1. **修改 UI 文件**: 使用 Qt Designer 修改 `resource/launcher.ui` 文件，添加或修改界面组件。如果要添加新的 GUI ，请也在 `resource/` 目录下创建新的 .ui 文件，并修改对应的 hps_rqt_launch/hps_rqt_launch_plugin.py 文件。
2. **生成 Python 代码**: 使用 `tools/ui2py.py` 脚本将修改后的 .ui 文件转换为 Python 代码，生成在 `hps_rqt_launch/ui/hps_rqt_launch_ui.py`。
3. **实现后端逻辑**: 在 `hps_rqt_launch/hps_rqt_launch_plugin.py` 中实现新的功能逻辑.

## 配置信息传递说明

GUI 的配置信息主要分为两种：

1. **启动时配置**: 这类配置只在点击"启动仿真“时发送，之后将保持不变。

    这类参数包括：
    - debug_mode: 是否开启调试模式
    - track: 选择的赛道
    - worlds: 选择的世界（即保存的几个预设环境）

2. **运行时配置**: 这类配置需要在 GUI 中被修改时实时发送出去。
