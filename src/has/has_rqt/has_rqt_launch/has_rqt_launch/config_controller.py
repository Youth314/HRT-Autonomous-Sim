import os
from pathlib import Path

import yaml

from ament_index_python.packages import get_package_share_directory

from python_qt_binding.QtCore import QUrl
from python_qt_binding.QtGui import QDesktopServices
from python_qt_binding.QtWidgets import (
    QCheckBox,
    QHBoxLayout,
    QLineEdit,
    QListWidgetItem,
    QPushButton,
    QSpinBox,
    QWidget,
)

from std_srvs.srv import Trigger

from has_rqt_launch.config_specs import (
    WIDGET_SPECS,
    TOPIC_SPECS,
    _topic_settings_name,
    nested_get,
    nested_set,
    nested_key,
)

# 赛道文件后缀：*.track.json 是唯一信源（YAML 中间层已移除，xacro 直接解析 JSON）
TRACK_FILE_SUFFIX = '.track.json'


class ConfigControllerMixin:
    """启动配置侧逻辑：配置读写、赛道映射、话题列表、QSettings 保存恢复、配置回调。"""

    # ========================= 配置读写 =========================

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

    # ========================= 赛道映射 =========================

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

    # ========================= 话题列表构建 =========================

    def _build_topic_list(self):
        """在 TopicGroupBox 的 TopicListWidget 中构建话题列表行：启用 | 话题名 | 频率 | 配置。"""
        self._topic_rows = {}
        self._ui.TopicListWidget.clear()

        for spec in TOPIC_SPECS:
            if not spec.list_row:
                continue

            item = QListWidgetItem(self._ui.TopicListWidget)
            row = QWidget()
            layout = QHBoxLayout(row)
            layout.setContentsMargins(6, 2, 6, 2)
            layout.setSpacing(8)

            check = QCheckBox('启用', row)
            name = QLineEdit(row)
            name.setPlaceholderText(spec.topic)
            rate = QSpinBox(row)
            rate.setRange(1, 200)
            button = QPushButton('配置', row)
            button.setToolTip(f'打开 {spec.config_file}')

            layout.addWidget(check)
            layout.addWidget(name, 1)
            layout.addWidget(rate)
            layout.addWidget(button)

            # 让 QListWidget 按行内控件自然高度显示，避免行被压扁/裁剪
            item.setSizeHint(row.sizeHint())
            self._ui.TopicListWidget.setItemWidget(item, row)
            self._topic_rows[spec.topic] = {
                'checkbox': check,
                'name': name,
                'rate': rate,
                'button': button,
            }

    def _open_system_config(self, config_file):
        """用系统默认编辑器打开 has_core/config/<file>（只读系统配置，symlink-install 下编辑直接落到源文件）。"""
        if not config_file:
            print('[WARN] 该配置项没有对应的节点配置文件。', flush=True)
            return
        try:
            package_share = get_package_share_directory('has_core')
        except Exception as e:
            print(f'[ERROR] 获取 has_core 包路径失败: {e}', flush=True)
            return
        # symlink-install 下 install/ 路径是软链，realpath 解析到真实的 src 路径，编辑直接落到源文件
        path = os.path.realpath(os.path.join(package_share, 'config', config_file))
        if not os.path.exists(path):
            print(f'[ERROR] 配置文件不存在: {path}', flush=True)
            return
        print(f'[INFO] 打开配置文件: {path}', flush=True)
        QDesktopServices.openUrl(QUrl.fromLocalFile(path))

    def _open_topic_config(self, spec):
        """打开列表行话题对应节点的配置文件（has_core/config/<file>）。"""
        self._open_system_config(spec.config_file)

    def _open_widget_config(self, spec):
        """打开顶层配置项（如规划仿真节点）对应节点的配置文件（has_core/config/<file>）。"""
        self._open_system_config(spec.config_file)

    # ========================= 配置初始化 =========================

    def load_start_config_to_gui(self):
        """将 start.yaml 的内容加载到 GUI 上"""
        # 首先读取配置文件，得到一个字典（缓存供 restore_settings 兜底使用）
        self.start_config = self.read_yaml(self.start_config_path)
        start_config = self.start_config

        # ============= 加载顶层配置项（注册表驱动；key 支持点路径嵌套键） =============
        for spec in WIDGET_SPECS:
            widget = getattr(self._ui, spec.attr)
            value = nested_get(start_config, spec.key, spec.default)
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

        # ============= 建图/定位模式单选 =============
        track_mode = track.get('track_mode', 'track_a')
        self._ui.TrackARadioButton.setChecked(track_mode != 'track_b')
        self._ui.TrackBRadioButton.setChecked(track_mode == 'track_b')

        # ============= 加载话题设置（注册表驱动） =============
        ros_topics = start_config.get('ros_topics', {})
        self._loaded_ros_topics = ros_topics
        for spec in TOPIC_SPECS:
            topic_config = ros_topics.get(spec.topic, {}) or {}
            if spec.list_row:
                row = self._topic_rows[spec.topic]
                row['checkbox'].setChecked(bool(topic_config.get('enabled', False)))
                row['name'].setText(str(topic_config.get('topic_name', spec.topic)))
                if spec.has_rate:
                    row['rate'].setValue(int(topic_config.get('pub_rate', spec.default_rate)))
            else:
                getattr(self._ui, spec.prefix + 'CheckBox').setChecked(
                    bool(topic_config.get('enabled', False)))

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
                },
                # 随机发车位姿（开关 + seed）：保留既有 launch.yaml 中的值
                #（如无头脚本已置 enabled），避免 StartSim 整体重写 launch.yaml 时丢失。
                'start_pose_random': self._load_start_pose_random(),
                # 建图/定位模式（track_a/track_b）：来自 TrackMode 单选按钮
                'track_mode': self._track_mode_value(),
            },
            'ros_topics': {},
        }

        # 顶层配置项（注册表驱动；key 支持点路径嵌套键）
        for spec in WIDGET_SPECS:
            widget = getattr(self._ui, spec.attr)
            if spec.kind == 'bool':
                nested_set(self.current_config, spec.key, widget.isChecked())
            else:
                nested_set(self.current_config, spec.key, spec.to_config(widget.value()))

        # 话题配置项（注册表驱动）
        loaded = getattr(self, '_loaded_ros_topics', {})
        for spec in TOPIC_SPECS:
            if spec.list_row:
                row = self._topic_rows[spec.topic]
                topic_config = {
                    'enabled': row['checkbox'].isChecked(),
                    'topic_name': row['name'].text().strip(),
                }
                if spec.has_rate:
                    topic_config['pub_rate'] = row['rate'].value()
            else:
                # 独立开关的话题名不在 GUI 编辑，沿用已加载配置中的值
                loaded_topic = loaded.get(spec.topic, {}) or {}
                topic_config = {
                    'enabled': getattr(self._ui, spec.prefix + 'CheckBox').isChecked(),
                    'topic_name': loaded_topic.get('topic_name', spec.topic),
                }
            self.current_config['ros_topics'][spec.topic] = topic_config

    def _load_start_pose_random(self):
        """读取既有 launch.yaml 的 track.start_pose_random；无则用默认关闭值。"""
        default = {'enabled': False, 'seed': -1}
        launch_path = getattr(self, 'has_core_config_path', '')
        if not launch_path or not os.path.exists(launch_path):
            return default
        try:
            with open(launch_path, 'r') as f:
                launch_config = yaml.safe_load(f) or {}
            preserved = (launch_config.get('track', {}) or {}).get('start_pose_random', {}) or {}
            if preserved:
                return {**default, **preserved}
        except Exception:
            pass
        return default

    def _track_mode_value(self):
        """当前 TrackMode 单选按钮对应的 track_mode 取值（track_a/track_b）。"""
        return 'track_b' if self._ui.TrackBRadioButton.isChecked() else 'track_a'

    def get_selected_track_config(self):
        """读取当前下拉框选中的赛道配置（track.json；yaml.safe_load 可直接解析 JSON）。"""
        track_file_name = self._ui.TrackSelector.currentText()
        return self.read_yaml(os.path.join(self.has_description_tracks_dir, track_file_name))

    def update_track_thumbnail(self):
        """刷新赛道缩略图。"""
        track_config = self.get_selected_track_config()
        self.track_viewer.render_track(track_config)

    def init_config(self):
        """路径配置初始化（通过 ROS2 install 目录自动查找）"""
        try:
            # 获取本包的 install 路径
            package_share_dir = get_package_share_directory('has_rqt_launch')
            self.start_config_path = os.path.join(package_share_dir, 'config', 'start.yaml')
        except Exception as e:
            print(f'[ERROR] 获取 has_rqt_launch 包路径失败: {e}', flush=True)
            import sys
            sys.exit(1)

        try:
            # 获取 has_description 包的 tracks 路径
            has_description_share_dir = get_package_share_directory('has_description')
            self.has_description_tracks_dir = os.path.join(has_description_share_dir, 'tracks')
        except Exception as e:
            print(f'[ERROR] 获取 has_description 包路径失败: {e}', flush=True)
            import sys
            sys.exit(1)

        try:
            # 获取配置文件路径
            has_config_dir = os.getenv('HAS_CONFIG_DIR')  # 从环境变量获取配置文件目录
            if not has_config_dir:
                raise ValueError("HAS_CONFIG_DIR 未设置，请先运行 source scripts/setup_envs.sh 设置环境变量")
            self.has_core_config_path = os.path.join(has_config_dir, 'launch.yaml')
        except Exception as e:
            print(f'[ERROR] 获取配置文件路径失败: {e}', flush=True)
            import sys
            sys.exit(1)

        try:
            # 获取基础世界文件路径
            has_gazebo_share_dir = get_package_share_directory('has_gazebo')
            self.base_sdf_path = os.path.join(has_gazebo_share_dir, 'worlds', 'base.sdf')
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
        """加载所有下拉列表与话题列表"""
        self.load_files_to_qcombo("tracks", self.has_description_tracks_dir, self._ui.TrackSelector, TRACK_FILE_SUFFIX)
        self._build_topic_list()

    # ========================= QSettings 保存恢复 =========================

    def save_settings(self, plugin_settings, instance_settings):
        """Save all widget states to instance_settings for rqt perspective persistence."""
        ui = self._ui

        # 顶层配置项（注册表驱动，存控件侧原始值；key 支持点路径嵌套键）
        for spec in WIDGET_SPECS:
            widget = getattr(ui, spec.attr)
            value = widget.isChecked() if spec.kind == 'bool' else widget.value()
            instance_settings.set_value(f'widgets/{nested_key(spec.key)}', value)

        # 话题配置项（注册表驱动）
        for spec in TOPIC_SPECS:
            clean_name = _topic_settings_name(spec.topic)
            if spec.list_row:
                row = self._topic_rows[spec.topic]
                instance_settings.set_value(f'widgets/ros_topics/{clean_name}/enabled',
                                            row['checkbox'].isChecked())
                instance_settings.set_value(f'widgets/ros_topics/{clean_name}/topic_name',
                                            row['name'].text())
                if spec.has_rate:
                    instance_settings.set_value(f'widgets/ros_topics/{clean_name}/pub_rate',
                                                row['rate'].value())
            else:
                instance_settings.set_value(f'widgets/ros_topics/{clean_name}/enabled',
                                            getattr(ui, spec.prefix + 'CheckBox').isChecked())

        instance_settings.set_value('widgets/track/name', ui.TrackSelector.currentText())
        instance_settings.set_value('widgets/track/track_mode', self._track_mode_value())

        # UI 状态：最后使用的 tab 与右侧工具箱页
        instance_settings.set_value('widgets/ui/tab_index', ui.MainHorizontalTabWidget.currentIndex())
        instance_settings.set_value('widgets/ui/toolbox_index', ui.toolBox.currentIndex())

        # NOTE: track.start_pose is NOT persisted — derived from track YAML files

    @staticmethod
    def _coerce_bool(value):
        """Coerce QSettings INI-serialized bool strings back to Python bool."""
        return value in [True, 'true', '1', 1]

    def restore_settings(self, plugin_settings, instance_settings):
        """Restore widget states from rqt settings, with start.yaml fallback and migration."""
        launch_path = getattr(self, 'has_core_config_path', '')

        # Step A: Migration — import existing launch.yaml if no rqt settings exist
        has_saved_settings = instance_settings.contains('widgets/gazebo_log')
        if not has_saved_settings and os.path.exists(launch_path):
            try:
                launch_config = self.read_yaml(launch_path)
                if launch_config:
                    # 迁移顶层配置项（注册表驱动，value 型转为控件侧单位；key 支持点路径嵌套键）
                    for spec in WIDGET_SPECS:
                        value = nested_get(launch_config, spec.key, None)
                        if value is not None:
                            if spec.kind != 'bool':
                                value = spec.from_config(value)
                            instance_settings.set_value(f'widgets/{nested_key(spec.key)}', value)

                    # Migrate track name
                    if 'track' in launch_config and 'name' in launch_config['track']:
                        instance_settings.set_value('widgets/track/name', launch_config['track']['name'])
                    if 'track' in launch_config and 'track_mode' in launch_config['track']:
                        instance_settings.set_value('widgets/track/track_mode', launch_config['track']['track_mode'])

                    # 迁移话题配置（注册表驱动）
                    if 'ros_topics' in launch_config:
                        for spec in TOPIC_SPECS:
                            topic_config = launch_config['ros_topics'].get(spec.topic, {}) or {}
                            clean_name = _topic_settings_name(spec.topic)
                            if 'enabled' in topic_config:
                                instance_settings.set_value(f'widgets/ros_topics/{clean_name}/enabled', topic_config['enabled'])
                            if 'topic_name' in topic_config:
                                instance_settings.set_value(f'widgets/ros_topics/{clean_name}/topic_name', topic_config['topic_name'])
                            if spec.has_rate and 'pub_rate' in topic_config:
                                instance_settings.set_value(f'widgets/ros_topics/{clean_name}/pub_rate', topic_config['pub_rate'])
            except Exception:
                pass  # Migration failure is non-fatal

        # Step B: Restore widget states with start.yaml fallback
        start = getattr(self, 'start_config', {})
        ros_defaults = start.get('ros_topics', {})
        ui = self._ui

        # 顶层配置项（注册表驱动；key 支持点路径嵌套键）
        for spec in WIDGET_SPECS:
            widget = getattr(ui, spec.attr)
            fallback = nested_get(start, spec.key, spec.default)
            settings_key = f'widgets/{nested_key(spec.key)}'
            if spec.kind == 'bool':
                widget.setChecked(
                    self._coerce_bool(instance_settings.value(settings_key, fallback)))
            else:
                stored = instance_settings.value(settings_key, None)
                if stored is None:
                    # 无存档值：从配置侧默认值转换为控件侧单位
                    widget.setValue(spec.from_config(fallback))
                elif spec.kind == 'double':
                    # 存档值为控件侧原始单位（浮点），直接回填
                    widget.setValue(float(stored))
                else:
                    # 存档值为控件侧原始单位（整数），直接回填
                    widget.setValue(int(round(float(stored))))

        # 话题配置项（注册表驱动）
        for spec in TOPIC_SPECS:
            clean_name = _topic_settings_name(spec.topic)
            topic = ros_defaults.get(spec.topic, {})
            if spec.list_row:
                row = self._topic_rows[spec.topic]
                row['checkbox'].setChecked(
                    self._coerce_bool(instance_settings.value(f'widgets/ros_topics/{clean_name}/enabled', topic.get('enabled', False))))
                row['name'].setText(
                    str(instance_settings.value(f'widgets/ros_topics/{clean_name}/topic_name', topic.get('topic_name', spec.topic))))
                if spec.has_rate:
                    row['rate'].setValue(
                        int(instance_settings.value(f'widgets/ros_topics/{clean_name}/pub_rate', topic.get('pub_rate', spec.default_rate))))
            else:
                getattr(ui, spec.prefix + 'CheckBox').setChecked(
                    self._coerce_bool(instance_settings.value(f'widgets/ros_topics/{clean_name}/enabled', topic.get('enabled', False))))
                # 独立开关的话题名不回填控件（无控件），直接同步到 current_config
                saved_name = instance_settings.value(f'widgets/ros_topics/{clean_name}/topic_name', None)
                if saved_name is not None and spec.topic in self.current_config.get('ros_topics', {}):
                    self.current_config['ros_topics'][spec.topic]['topic_name'] = str(saved_name)

        # Track selector
        start_track = start.get('track', {}).get('name', '')
        saved_track = str(instance_settings.value('widgets/track/name', start_track))
        if saved_track.endswith('.yaml'):
            # 兼容旧版 rqt 缓存（YAML 中间层时代的条目）
            saved_track = saved_track[:-len('.yaml')] + TRACK_FILE_SUFFIX
        ui.TrackSelector.setCurrentText(saved_track)

        # 建图/定位模式单选（start.yaml 默认 track_a）
        start_track_mode = start.get('track', {}).get('track_mode', 'track_a')
        saved_track_mode = str(instance_settings.value('widgets/track/track_mode', start_track_mode))
        ui.TrackARadioButton.setChecked(saved_track_mode != 'track_b')
        ui.TrackBRadioButton.setChecked(saved_track_mode == 'track_b')

        # UI 状态：恢复最后使用的 tab 与工具箱页（无存档时默认"启动配置"）
        tab_index = int(instance_settings.value('widgets/ui/tab_index', 0))
        tab_index = max(0, min(tab_index, ui.MainHorizontalTabWidget.count() - 1))
        ui.MainHorizontalTabWidget.setCurrentIndex(tab_index)

        toolbox_index = int(instance_settings.value('widgets/ui/toolbox_index', 0))
        toolbox_index = max(0, min(toolbox_index, ui.toolBox.count() - 1))
        ui.toolBox.setCurrentIndex(toolbox_index)

    # ======================== 信号接线 =========================

    def connect_config_signals(self):
        """连接配置页信号：注册表配置项 + 话题列表 + 赛道下拉列表"""
        # 顶层配置项（注册表驱动）
        for spec in WIDGET_SPECS:
            widget = getattr(self._ui, spec.attr)
            if spec.kind == 'bool':
                widget.toggled.connect(
                    lambda checked, s=spec: self._on_bool_spec_toggled(s, checked))
            else:
                widget.valueChanged.connect(
                    lambda value, s=spec: self._on_value_spec_changed(s, value))
            if spec.config_button:
                getattr(self._ui, spec.config_button).clicked.connect(
                    lambda checked=False, s=spec: self._open_widget_config(s))

        # 话题配置项（注册表驱动）
        for spec in TOPIC_SPECS:
            if spec.list_row:
                row = self._topic_rows[spec.topic]
                row['checkbox'].toggled.connect(
                    lambda checked, s=spec: self._on_topic_enabled_toggled(s, checked))
                if spec.has_rate:
                    row['rate'].valueChanged.connect(
                        lambda value, s=spec: self._on_topic_rate_changed(s, value))
                row['name'].textChanged.connect(
                    lambda text, s=spec: self._on_topic_name_changed(s, text))
                row['button'].clicked.connect(
                    lambda checked=False, s=spec: self._open_topic_config(s))
            else:
                getattr(self._ui, spec.prefix + 'CheckBox').toggled.connect(
                    lambda checked, s=spec: self._on_topic_enabled_toggled(s, checked))

        # Track 设置
        self._ui.TrackSelector.currentIndexChanged.connect(self.on_TrackSelector_currentIndexChanged)
        self._ui.TrackSelectorRefreshButton.clicked.connect(self.on_TrackSelectorRefreshButton_clicked)

        # 随机发车位姿：按钮每点一次调用一次服务；「配置」按钮打开采样参数系统配置。
        self._ui.RandomStartPosePushButton.clicked.connect(self._call_randomize_start_pose)
        self._ui.RandomStartPoseConfigPushButton.clicked.connect(
            lambda checked=False: self._open_system_config('start_pose_random.yaml'))

        # 复位初始位姿：以 track.json 蓝图 start_pose 覆写 launch.yaml 的 track.start_pose。
        self._ui.ResetStartPosePushButton.clicked.connect(self._call_reset_start_pose)

        # 建图/定位模式单选：切换即同步 track_mode 到 current_config。
        self._ui.TrackARadioButton.toggled.connect(self._on_track_mode_toggled)
        self._ui.TrackBRadioButton.toggled.connect(self._on_track_mode_toggled)

    # ======================== 配置回调 =========================
    # 注册表配置项由通用回调处理；专用回调保持 on_<组件名>_<事件名> 命名

    def _on_bool_spec_toggled(self, spec, checked):
        """布尔配置项（CheckBox）切换的通用回调（key 支持点路径嵌套键）"""
        nested_set(self.current_config, spec.key, checked)

    def _on_value_spec_changed(self, spec, value):
        """数值配置项（SpinBox）变化的通用回调（经 to_config 转换后写入配置）"""
        nested_set(self.current_config, spec.key, spec.to_config(value))

    def _on_topic_enabled_toggled(self, spec, checked):
        """话题开关切换的通用回调"""
        self.current_config['ros_topics'][spec.topic]['enabled'] = checked

    def _on_topic_rate_changed(self, spec, value):
        """话题发布频率变化的通用回调"""
        self.current_config['ros_topics'][spec.topic]['pub_rate'] = value

    def _on_topic_name_changed(self, spec, text):
        """话题名变化的通用回调"""
        self.current_config['ros_topics'][spec.topic]['topic_name'] = text.strip()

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

    def _call_randomize_start_pose(self):
        """「随机初始化位姿」按钮：每点一次调用一次 /randomize_start_pose 服务，
        由 randomize_start_pose_node 生成并覆写 launch.yaml 的 track.start_pose。
        """
        client = self.node.create_client(Trigger, '/randomize_start_pose')
        if not client.wait_for_service(timeout_sec=2.0):
            print('[WARN] randomize_start_pose 服务不可用（仿真未运行？），本次未生成。', flush=True)
            self.node.destroy_client(client)
            return
        request = Trigger.Request()
        future = client.call_async(request)
        future.add_done_callback(lambda f: self._on_randomize_done(client, f))

    def _on_randomize_done(self, client, future):
        """服务响应回调（ROS 线程）：把生成的位姿注册进 current_config 并打印。"""
        try:
            response = future.result()
        except Exception as e:
            print(f'[ERROR] 随机发车位姿调用失败: {e}', flush=True)
        else:
            if response.success:
                print(f'[INFO] 随机发车位姿已写入 launch.yaml: {response.message}', flush=True)
                pose = self._parse_pose_message(response.message)
                if pose is not None:
                    # 注册进 current_config，保证 StartSim 落盘的就是本次随机位姿。
                    self.current_config.setdefault('track', {})['start_pose'] = pose
            else:
                print(f'[WARN] 随机发车位姿失败: {response.message}', flush=True)
        finally:
            try:
                self.node.destroy_client(client)
            except Exception:
                pass

    def _on_track_mode_toggled(self, _checked=False):
        """TrackA/TrackB 单选切换：同步 track_mode 到 current_config。"""
        self.current_config.setdefault('track', {})['track_mode'] = self._track_mode_value()

    def _call_reset_start_pose(self):
        """「复位初始位姿」按钮：调用 /reset_start_pose 服务，
        由 randomize_start_pose_node 以 track.json 蓝图 start_pose 覆写 launch.yaml 的 track.start_pose。
        """
        client = self.node.create_client(Trigger, '/reset_start_pose')
        if not client.wait_for_service(timeout_sec=2.0):
            print('[WARN] reset_start_pose 服务不可用（仿真未运行？），本次未复位。', flush=True)
            self.node.destroy_client(client)
            return
        request = Trigger.Request()
        future = client.call_async(request)
        future.add_done_callback(lambda f: self._on_reset_done(client, f))

    def _on_reset_done(self, client, future):
        """服务响应回调（ROS 线程）：把复位后的位姿注册进 current_config 并打印。"""
        try:
            response = future.result()
        except Exception as e:
            print(f'[ERROR] 复位初始位姿调用失败: {e}', flush=True)
        else:
            if response.success:
                print(f'[INFO] 初始位姿已复位为真实值并写入 launch.yaml: {response.message}', flush=True)
                pose = self._parse_pose_message(response.message)
                if pose is not None:
                    self.current_config.setdefault('track', {})['start_pose'] = pose
            else:
                print(f'[WARN] 复位初始位姿失败: {response.message}', flush=True)
        finally:
            try:
                self.node.destroy_client(client)
            except Exception:
                pass

    @staticmethod
    def _parse_pose_message(message):
        """解析服务响应消息 "x=.. y=.. z=.. roll=.. pitch=.. yaw=.. seed=.." 为位姿 dict。"""
        import re
        fields = {}
        for token in message.split():
            match = re.match(r'^([a-z]+)=([-+0-9.eE]+)$', token)
            if match and match.group(1) in ('x', 'y', 'z', 'roll', 'pitch', 'yaw'):
                fields[match.group(1)] = float(match.group(2))
        if len(fields) < 6:
            return None
        return fields

    def on_TrackSelectorRefreshButton_clicked(self):
        """处理刷新赛道文件列表按钮点击事件的回调函数"""
        # 刷新赛道列表
        self.load_files_to_qcombo("Tracks", self.has_description_tracks_dir, self._ui.TrackSelector, TRACK_FILE_SUFFIX)
        # 刷新赛道缩略图
        self.update_track_thumbnail()
