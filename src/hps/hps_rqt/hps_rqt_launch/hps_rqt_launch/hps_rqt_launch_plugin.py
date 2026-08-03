import os
import yaml
import subprocess
from datetime import datetime
import shlex
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Tuple

from ament_index_python.packages import get_package_share_directory

from python_qt_binding.QtWidgets import QWidget
from qt_gui.plugin import Plugin

# 导入pyuic生成的UI类
from hps_rqt_launch.ui.hps_launch_ui import Ui_HRTPerceptionSimLaunch

from hps_rqt_launch.track_viewer import TrackViewer

# 赛道文件后缀：*.track.json 是唯一信源（YAML 中间层已移除，xacro 直接解析 JSON）
TRACK_FILE_SUFFIX = '.track.json'


# ==================== 控件配置注册表 ====================
# 每个配置项一条声明：launch.yaml 键、控件名、类型、默认值、双向转换。
# 新增配置项只需在 .ui 中拖入控件后在此加一行，
# 信号接线 / start.yaml 加载 / current_config 构建 / QSettings 保存恢复 / 迁移全部自动完成。

@dataclass(frozen=True)
class WidgetSpec:
    """顶层配置项（launch.yaml 顶层键）与控件的映射"""
    key: str                                        # launch.yaml 顶层键
    attr: str                                       # 控件在 ui 对象上的属性名
    kind: str                                       # 'bool'（CheckBox）或 'value'（SpinBox）
    default: Any                                    # 配置侧默认值（与 launch.yaml 同单位）
    to_config: Callable[[Any], Any] = lambda v: v   # 控件值 -> 配置值
    from_config: Callable[[Any], Any] = lambda v: v  # 配置值 -> 控件值


@dataclass(frozen=True)
class TopicSpec:
    """ros_topics 配置项：三联控件（开关 + 频率 + 模式）或仅开关"""
    topic: str                              # ROS 话题名（launch.yaml ros_topics 下的键）
    prefix: str                             # 控件名前缀：<prefix>CheckBox / <prefix>PubRateSpinBox / <prefix>PubModeComboBox
    default_rate: int = 10
    default_mode: str = 'Timer'
    modes: Tuple[str, ...] = ('Timer', 'Trigger')  # pub_mode 可选项
    has_rate: bool = True
    has_mode: bool = True


# 顶层配置项
WIDGET_SPECS = [
    WidgetSpec('gazebo_log', 'GazeboLogCheckBox', 'bool', False),
    WidgetSpec('gazebo_auto_run', 'GazeboAutoRunCheckBox', 'bool', False),
    WidgetSpec('gazebo_headless', 'GazeboHeadlessModeCheckBox', 'bool', False),
    WidgetSpec('terminal_log_output', 'TerminalLogOutputCheckBox', 'bool', False),
    WidgetSpec('control_snapshot', 'ControlSnapshotCheckBox', 'bool', False),
    WidgetSpec('foxglove_bridge', 'FoxgloveBridgeCheckBox', 'bool', False),
    WidgetSpec('final_waypoints_sub_node', 'FinalWaypointsSubNodeCheckBox', 'bool', False),
    # 执行器命令延迟：launch.yaml 存秒，UI 以毫秒显示
    WidgetSpec('command_delay', 'ControllerDelaySpinBox', 'value', 0.0,
               to_config=lambda ms: ms / 1000.0,
               from_config=lambda s: int(round(float(s) * 1000.0))),
]

# ros_topics 配置项
TOPIC_SPECS = [
    TopicSpec('/sense_cone_bbox', 'SenseConeBBox', default_rate=20, modes=('Timer',)),
    TopicSpec('/INSOutput', 'INSOutput', default_rate=100),
    TopicSpec('/current_pose', 'CurrentPose', default_rate=10),
    TopicSpec('/lidar_output', 'LidarOutput', default_rate=10, modes=('Timer',)),
    TopicSpec('/ECU_msg', 'AutoResGo', has_rate=False, has_mode=False),
    TopicSpec('/core/global_map', 'GlobalMapPub', has_rate=False, has_mode=False),
]


def _topic_settings_name(topic):
    """QSettings 键使用的话题名（与迁移逻辑一致）：/core/global_map -> core_global_map"""
    return topic.strip('/').replace('/', '_')


class HpsRqtLaunchPlugin(Plugin):
    def __init__(self, context):
        """插件初始化函数"""
        super(HpsRqtLaunchPlugin, self).__init__(context)
        self.context = context

        self.current_config = {}  # 当前 GUI 配置字典

        self.track_config = {}  # 当前选择赛道的配置字典（从对应的 *.track.json 文件中读取）

        # 初始化 rqt 插件
        self.init_plugin()
        # 初始化路径配置
        self.init_config()

        # 加载下拉列表
        self.load_qcombo()
        # 加载启动配置到 GUI 上
        self.load_start_config_to_gui()
        # 初始化 current_config 字典
        self.init_current_config()
        # 初始化时同步刷新赛道缩略图
        self.update_track_thumbnail()

        # 连接信号和槽（放在最后，避免初始化加载阶段触发回调）
        self.connect_signals()

    def connect_signals(self):
        """连接信号和槽的函数"""
        # 顶层配置项（注册表驱动）
        for spec in WIDGET_SPECS:
            widget = getattr(self._ui, spec.attr)
            if spec.kind == 'bool':
                widget.toggled.connect(
                    lambda checked, s=spec: self._on_bool_spec_toggled(s, checked))
            else:
                widget.valueChanged.connect(
                    lambda value, s=spec: self._on_value_spec_changed(s, value))

        # 话题配置项（注册表驱动）
        for spec in TOPIC_SPECS:
            getattr(self._ui, spec.prefix + 'CheckBox').toggled.connect(
                lambda checked, s=spec: self._on_topic_enabled_toggled(s, checked))
            if spec.has_rate:
                getattr(self._ui, spec.prefix + 'PubRateSpinBox').valueChanged.connect(
                    lambda value, s=spec: self._on_topic_rate_changed(s, value))
            if spec.has_mode:
                getattr(self._ui, spec.prefix + 'PubModeComboBox').currentIndexChanged.connect(
                    lambda index, s=spec: self._on_topic_mode_changed(s, index))

        # 其他设置
        self._ui.StartSimButton.clicked.connect(self.on_StartSimulation_clicked)
        # Track 设置
        self._ui.TrackSelector.currentIndexChanged.connect(self.on_TrackSelector_currentIndexChanged)
        self._ui.TrackSelectorRefreshButton.clicked.connect(self.on_TrackSelectorRefreshButton_clicked)

    # ========================= 初始化 =========================

    # 配置文件解析相关
    def read_yaml(self, config_file_path):
        """通过文件名解析 YAML 配置文件，返回一个字典"""
        try:
            with open(config_file_path, 'r') as file:
                return yaml.safe_load(file)
        except Exception as e:
            print(f'[ERROR] 解析 YAML 配置文件失败: {e}', flush=True)
            return {}

    def save_config_to_yaml(self, config_file_path):
        """将配置（字典）保存到yaml文件"""
        yaml.safe_dump(self.current_config, open(config_file_path, 'w'))

    def track_name_to_relative_file(self, track_name):
        value = str(track_name or '').strip()
        if value.startswith('/'):
            parts = value.strip('/').split('/')
            if len(parts) == 2 and parts[0] and parts[1]:
                return os.path.join(parts[0], f'{parts[1]}{TRACK_FILE_SUFFIX}')
        if not value:
            return ''
        return os.path.join('default', f'{value}{TRACK_FILE_SUFFIX}')

    def relative_file_to_track_name(self, relative_path):
        normalized = Path(relative_path).as_posix().strip('/')
        stem = normalized[:-len(TRACK_FILE_SUFFIX)] if normalized.endswith(TRACK_FILE_SUFFIX) else normalized
        parts = stem.split('/')
        if len(parts) == 1:
            return f'/default/{parts[0]}'
        scope = parts[0]
        track_id = parts[-1]
        return f'/{scope}/{track_id}'

    # rqt 插件初始化
    def load_start_config_to_gui(self):
        """将 start.yaml 的内容加载到 GUI 上"""
        # 首先读取配置文件，得到一个字典（缓存供 restore_settings 兜底使用）
        self.start_config = self.read_yaml(self.start_config_path)
        start_config = self.start_config

        # ============= 加载顶层配置项（注册表驱动） =============
        for spec in WIDGET_SPECS:
            widget = getattr(self._ui, spec.attr)
            value = start_config.get(spec.key, spec.default)
            if spec.kind == 'bool':
                widget.setChecked(bool(value))
            else:
                widget.setValue(spec.from_config(value))

        # ============= 加载赛道列表 =============
        track = start_config.get('track', '')
        track_name = track.get('name', '')
        track_file_name = self.track_name_to_relative_file(track_name)
        track_combo = self._ui.TrackSelector
        flag = False
        for i in range(track_combo.count()):
            if track_combo.itemText(i) == track_file_name:
                track_combo.setCurrentIndex(i)
                flag = True
                break
        # 如果没有找到对应项，设置为默认赛道（第一个）
        if not flag:
            print(f'[WARNING] 配置文件中的赛道 "{track_name}" 不在下拉列表中，已设置为默认赛道', flush=True)
            track_combo.setCurrentIndex(0)

        # ============= 加载话题设置（注册表驱动） =============
        ros_topics = start_config.get('ros_topics', {})
        for spec in TOPIC_SPECS:
            topic_config = ros_topics.get(spec.topic, {}) or {}
            getattr(self._ui, spec.prefix + 'CheckBox').setChecked(topic_config.get('enabled', False))
            if spec.has_mode:
                getattr(self._ui, spec.prefix + 'PubModeComboBox').setCurrentText(
                    topic_config.get('pub_mode', spec.default_mode))
            if spec.has_rate:
                getattr(self._ui, spec.prefix + 'PubRateSpinBox').setValue(
                    topic_config.get('pub_rate', spec.default_rate))

    def init_current_config(self):
        """根据 GUI 当前的设置初始化 current_config 字典"""
        track_config = self.get_selected_track_config()
        track_name = self.relative_file_to_track_name(self._ui.TrackSelector.currentText())

        start_pose_from_yaml = track_config.get('start_pose', {})
        self.current_config = {
            'track': {
                'name': track_name,
                'start_pose': {
                    'x': start_pose_from_yaml.get('x', 0.0),
                    'y': start_pose_from_yaml.get('y', 0.0),
                    'z': start_pose_from_yaml.get('z', 0.0),
                    'roll': start_pose_from_yaml.get('roll', 0.0),
                    'pitch': start_pose_from_yaml.get('pitch', 0.0),
                    'yaw': start_pose_from_yaml.get('yaw', 0.0),
                }
            },
            'ros_topics': {},
        }

        # 顶层配置项（注册表驱动）
        for spec in WIDGET_SPECS:
            widget = getattr(self._ui, spec.attr)
            if spec.kind == 'bool':
                self.current_config[spec.key] = widget.isChecked()
            else:
                self.current_config[spec.key] = spec.to_config(widget.value())

        # 话题配置项（注册表驱动）
        for spec in TOPIC_SPECS:
            topic_config = {'enabled': getattr(self._ui, spec.prefix + 'CheckBox').isChecked()}
            if spec.has_mode:
                topic_config['pub_mode'] = getattr(self._ui, spec.prefix + 'PubModeComboBox').currentText()
            if spec.has_rate:
                topic_config['pub_rate'] = getattr(self._ui, spec.prefix + 'PubRateSpinBox').value()
            self.current_config['ros_topics'][spec.topic] = topic_config

    def init_plugin(self):
        """插件初始化"""
        # 设置对象名称
        self.setObjectName('HpsRqtLaunchPlugin')
        # 创建QWidget实例并设置到widget上
        self._widget = QWidget()
        # 创建UI实例并设置到widget上
        self._ui = Ui_HRTPerceptionSimLaunch()
        self._ui.setupUi(self._widget)
        # 赛道缩略图渲染器
        self.track_viewer = TrackViewer(self._ui.TrackGraphicsView)
        # 将widget添加到用户界面
        self.context.add_widget(self._widget)
        # 覆盖 rqt 默认窗口标题（默认是 "<包名>__<插件名> - rqt"）
        self._widget.window().setWindowTitle('HPS Launcher')

    def get_selected_track_config(self):
        """读取当前下拉框选中的赛道配置（track.json；yaml.safe_load 可直接解析 JSON）。"""
        track_file_name = self._ui.TrackSelector.currentText()
        return self.read_yaml(os.path.join(self.hps_description_tracks_dir, track_file_name))

    def update_track_thumbnail(self):
        """刷新赛道缩略图。"""
        track_config = self.get_selected_track_config()
        self.track_viewer.render_track(track_config)

    # 配置初始化
    def init_config(self):
        """路径配置初始化（通过 ROS2 install 目录自动查找）"""
        try:
            # 获取本包的 install 路径
            package_share_dir = get_package_share_directory('hps_rqt_launch')
            self.start_config_path = os.path.join(package_share_dir, 'config', 'start.yaml')
        except Exception as e:
            print(f'[ERROR] 获取 hps_rqt_launch 包路径失败: {e}', flush=True)
            import sys
            sys.exit(1)

        try:
            # 获取 hps_description 包的 tracks 路径
            hps_description_share_dir = get_package_share_directory('hps_description')
            self.hps_description_tracks_dir = os.path.join(hps_description_share_dir, 'tracks')
        except Exception as e:
            print(f'[ERROR] 获取 hps_description 包路径失败: {e}', flush=True)
            import sys
            sys.exit(1)

        try:
            # 获取配置文件路径
            hps_config_dir = os.getenv('HPS_CONFIG_DIR')  # 从环境变量获取配置文件目录
            if not hps_config_dir:
                raise ValueError("HPS_CONFIG_DIR 未设置，请先运行 source scripts/setup_envs.sh 设置环境变量")
            self.hps_core_config_path = os.path.join(hps_config_dir, 'launch.yaml')
        except Exception as e:
            print(f'[ERROR] 获取配置文件路径失败: {e}', flush=True)
            import sys
            sys.exit(1)

        try:
            # 获取基础世界文件路径
            hps_gazebo_share_dir = get_package_share_directory('hps_gazebo')
            self.base_sdf_path = os.path.join(hps_gazebo_share_dir, 'worlds', 'base.sdf')
        except Exception as e:
            print(f'[ERROR] 获取 base.sdf 路径失败: {e}', flush=True)
            import sys
            sys.exit(1)

    # ======================== 辅助函数 ========================

    # 下拉列表相关
    def load_files_to_qcombo(self, name, directory, combo, extension=None):
        """
        将指定目录下（仅第一层）的所有文件和文件夹名加载到 QComboBox。
        extension: 可选，指定后只加载该后缀的文件，否则全部加载。
        """
        # 先阻断信号，避免在加载时触发事件
        combo.blockSignals(True)
        combo.clear()
        if os.path.exists(directory):
            root = Path(directory)
            if extension:
                for file_path in sorted(root.rglob(f'*{extension}')):
                    if file_path.is_file():
                        combo.addItem(file_path.relative_to(root).as_posix())
            else:
                for entry in sorted(root.iterdir()):
                    combo.addItem(entry.name)
        else:
            print(f'{name} 目录不存在: {directory}', flush=True)
        # 加载完成后恢复信号
        combo.blockSignals(False)

    def load_qcombo(self):
        """加载所有下拉列表"""
        self.load_files_to_qcombo("tracks", self.hps_description_tracks_dir, self._ui.TrackSelector, TRACK_FILE_SUFFIX)
        # 话题发布模式下拉列表（注册表驱动）
        for spec in TOPIC_SPECS:
            if spec.has_mode:
                getattr(self._ui, spec.prefix + 'PubModeComboBox').addItems(list(spec.modes))

    def save_settings(self, plugin_settings, instance_settings):
        """Save all widget states to instance_settings for rqt perspective persistence."""
        ui = self._ui

        # 顶层配置项（注册表驱动，存控件侧原始值）
        for spec in WIDGET_SPECS:
            widget = getattr(ui, spec.attr)
            value = widget.isChecked() if spec.kind == 'bool' else widget.value()
            instance_settings.set_value(f'widgets/{spec.key}', value)

        # 话题配置项（注册表驱动）
        for spec in TOPIC_SPECS:
            clean_name = _topic_settings_name(spec.topic)
            instance_settings.set_value(f'widgets/ros_topics/{clean_name}/enabled',
                                        getattr(ui, spec.prefix + 'CheckBox').isChecked())
            if spec.has_rate:
                instance_settings.set_value(f'widgets/ros_topics/{clean_name}/pub_rate',
                                            getattr(ui, spec.prefix + 'PubRateSpinBox').value())
            if spec.has_mode:
                instance_settings.set_value(f'widgets/ros_topics/{clean_name}/pub_mode',
                                            getattr(ui, spec.prefix + 'PubModeComboBox').currentText())

        instance_settings.set_value('widgets/track/name', ui.TrackSelector.currentText())

        # NOTE: track.start_pose is NOT persisted — derived from track YAML files

    @staticmethod
    def _coerce_bool(value):
        """Coerce QSettings INI-serialized bool strings back to Python bool."""
        return value in [True, 'true', '1', 1]

    def restore_settings(self, plugin_settings, instance_settings):
        """Restore widget states from rqt settings, with start.yaml fallback and migration."""
        launch_path = getattr(self, 'hps_core_config_path', '')

        # Step A: Migration — import existing launch.yaml if no rqt settings exist
        has_saved_settings = instance_settings.contains('widgets/gazebo_log')
        if not has_saved_settings and os.path.exists(launch_path):
            try:
                launch_config = self.read_yaml(launch_path)
                if launch_config:
                    # 迁移顶层配置项（注册表驱动，value 型转为控件侧单位）
                    for spec in WIDGET_SPECS:
                        if spec.key in launch_config:
                            value = launch_config[spec.key]
                            if spec.kind != 'bool':
                                value = spec.from_config(value)
                            instance_settings.set_value(f'widgets/{spec.key}', value)

                    # Migrate track name
                    if 'track' in launch_config and 'name' in launch_config['track']:
                        instance_settings.set_value('widgets/track/name', launch_config['track']['name'])

                    # 迁移话题配置（注册表驱动）
                    if 'ros_topics' in launch_config:
                        for spec in TOPIC_SPECS:
                            topic_config = launch_config['ros_topics'][spec.topic]
                            clean_name = _topic_settings_name(spec.topic)
                            if 'enabled' in topic_config:
                                instance_settings.set_value(f'widgets/ros_topics/{clean_name}/enabled', topic_config['enabled'])
                            if spec.has_mode and 'pub_mode' in topic_config:
                                instance_settings.set_value(f'widgets/ros_topics/{clean_name}/pub_mode', topic_config['pub_mode'])
                            if spec.has_rate and 'pub_rate' in topic_config:
                                instance_settings.set_value(f'widgets/ros_topics/{clean_name}/pub_rate', topic_config['pub_rate'])
            except Exception:
                pass  # Migration failure is non-fatal

        # Step B: Restore widget states with start.yaml fallback
        start = getattr(self, 'start_config', {})
        ros_defaults = start.get('ros_topics', {})
        ui = self._ui

        # 顶层配置项（注册表驱动）
        for spec in WIDGET_SPECS:
            widget = getattr(ui, spec.attr)
            fallback = start.get(spec.key, spec.default)
            if spec.kind == 'bool':
                widget.setChecked(
                    self._coerce_bool(instance_settings.value(f'widgets/{spec.key}', fallback)))
            else:
                stored = instance_settings.value(f'widgets/{spec.key}', None)
                if stored is None:
                    # 无存档值：从配置侧默认值转换为控件侧单位
                    widget.setValue(spec.from_config(fallback))
                else:
                    # 存档值为控件侧原始单位，直接回填
                    widget.setValue(int(round(float(stored))))

        # 话题配置项（注册表驱动）
        for spec in TOPIC_SPECS:
            clean_name = _topic_settings_name(spec.topic)
            topic = ros_defaults.get(spec.topic, {})
            getattr(ui, spec.prefix + 'CheckBox').setChecked(
                self._coerce_bool(instance_settings.value(f'widgets/ros_topics/{clean_name}/enabled', topic.get('enabled', False))))
            if spec.has_rate:
                getattr(ui, spec.prefix + 'PubRateSpinBox').setValue(
                    int(instance_settings.value(f'widgets/ros_topics/{clean_name}/pub_rate', topic.get('pub_rate', spec.default_rate))))
            if spec.has_mode:
                getattr(ui, spec.prefix + 'PubModeComboBox').setCurrentText(
                    str(instance_settings.value(f'widgets/ros_topics/{clean_name}/pub_mode', topic.get('pub_mode', spec.default_mode))))

        # Track selector
        start_track = start.get('track', {}).get('name', '')
        saved_track = str(instance_settings.value('widgets/track/name', start_track))
        if saved_track.endswith('.yaml'):
            # 兼容旧版 rqt 缓存（YAML 中间层时代的条目）
            saved_track = saved_track[:-len('.yaml')] + TRACK_FILE_SUFFIX
        ui.TrackSelector.setCurrentText(saved_track)

    # ======================== GUI 回调 =========================
    # 注册表配置项由通用回调处理；专用回调保持 on_<组件名>_<事件名> 命名

    def _on_bool_spec_toggled(self, spec, checked):
        """布尔配置项（CheckBox）切换的通用回调"""
        self.current_config[spec.key] = checked

    def _on_value_spec_changed(self, spec, value):
        """数值配置项（SpinBox）变化的通用回调（经 to_config 转换后写入配置）"""
        self.current_config[spec.key] = spec.to_config(value)

    def _on_topic_enabled_toggled(self, spec, checked):
        """话题开关切换的通用回调"""
        self.current_config['ros_topics'][spec.topic]['enabled'] = checked

    def _on_topic_rate_changed(self, spec, value):
        """话题发布频率变化的通用回调"""
        self.current_config['ros_topics'][spec.topic]['pub_rate'] = value

    def _on_topic_mode_changed(self, spec, index):
        """话题发布模式变化的通用回调（索引无用，统一取 currentText）"""
        combo = getattr(self._ui, spec.prefix + 'PubModeComboBox')
        self.current_config['ros_topics'][spec.topic]['pub_mode'] = combo.currentText()

    def on_StartSimulation_clicked(self):
        """处理start按钮点击事件的回调函数"""
        self.save_config_to_yaml(self.hps_core_config_path)
        # 启动 Gazebo 仿真（通过 subprocess 启动 ros2 launch 命令）
        try:
            command = "ros2 launch hps_core hps_core.launch.py "
            if self._ui.TerminalLogOutputCheckBox.isChecked():
                # 使用 HPS_LOG_DIR
                log_dir = os.path.join(os.getenv('HPS_LOG_DIR'), 'terminal_logs')
                os.makedirs(log_dir, exist_ok=True)

                timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
                log_file_name = f'terminal_{timestamp}.log'
                log_file_path = os.path.join(log_dir, log_file_name)

                command += f"|& tee {shlex.quote(log_file_path)}"
            subprocess.Popen(command, shell=True, executable='/bin/bash', stdin=None, stdout=None, stderr=None)
        except Exception as e:
            print(f'[ERROR] 仿真系统启动失败: {e}', flush=True)

    def on_TrackSelector_currentIndexChanged(self):
        """处理赛道选择下拉列表变化事件的回调函数"""
        print(f"[INFO] 选择赛道: {self._ui.TrackSelector.currentText()}", flush=True)
        # 设置赛道名（由选中的相对路径映射为 /{scope}/{trackId}）
        track_config = self.get_selected_track_config()
        self.current_config['track']['name'] = self.relative_file_to_track_name(self._ui.TrackSelector.currentText())

        # 设置赛道配置中的赛车初始位姿（从对应的 track_config.yaml 文件中读取）
        self.current_config['track']['start_pose']['x'] = track_config['start_pose']['x']
        self.current_config['track']['start_pose']['y'] = track_config['start_pose']['y']
        self.current_config['track']['start_pose']['z'] = track_config['start_pose']['z']
        self.current_config['track']['start_pose']['roll'] = track_config['start_pose']['roll']
        self.current_config['track']['start_pose']['pitch'] = track_config['start_pose']['pitch']
        self.current_config['track']['start_pose']['yaw'] = track_config['start_pose']['yaw']

        # 刷新赛道缩略图
        self.update_track_thumbnail()

    def on_TrackSelectorRefreshButton_clicked(self):
        """处理刷新赛道文件列表按钮点击事件的回调函数"""
        # 刷新赛道列表
        self.load_files_to_qcombo("Tracks", self.hps_description_tracks_dir, self._ui.TrackSelector, TRACK_FILE_SUFFIX)
        # 刷新赛道缩略图
        self.update_track_thumbnail()
    # ==========================================================
