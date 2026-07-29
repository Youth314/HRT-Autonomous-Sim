import os
import yaml
import subprocess
from datetime import datetime
import shlex
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from python_qt_binding.QtWidgets import QWidget
from qt_gui.plugin import Plugin

# 导入pyuic生成的UI类
from hps_rqt_launch.ui.hps_launch_ui import Ui_HRTPerceptionSimLaunch

from hps_rqt_launch.track_viewer import TrackViewer

# 赛道文件后缀：*.track.json 是唯一信源（YAML 中间层已移除，xacro 直接解析 JSON）
TRACK_FILE_SUFFIX = '.track.json'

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

        # 连接信号和槽
        self.connect_signals()
    
    def connect_signals(self):
        """连接信号和槽的函数"""
        # Log 设置
        self._ui.GazeboLogCheckBox.toggled.connect(self.on_GazeboLogCheckBox_toggled)
        self._ui.TerminalLogOutputCheckBox.toggled.connect(self.on_TerminalLogOutputCheckBox_toggled)
        self._ui.ControlSnapshotCheckBox.toggled.connect(self.on_ControlSnapshotCheckBox_toggled)
        self._ui.ControllerDelaySpinBox.valueChanged.connect(self.on_ControllerDelaySpinBox_valueChanged)
        # 其他设置
        self._ui.StartSimButton.clicked.connect(self.on_StartSimulation_clicked)
        self._ui.FoxgloveBridgeCheckBox.toggled.connect(self.on_FoxgloveBridgeCheckBox_toggled)
        self._ui.FinalWaypointsSubNodeCheckBox.toggled.connect(self.on_FinalWaypointsSubNodeCheckBox_toggled)
        self._ui.AutoResGoCheckBox.toggled.connect(self.on_AutoResGoCheckBox_toggled)
        self._ui.GazeboAutoRunCheckBox.toggled.connect(self.on_GazeboAutoRunCheckBox_toggled)
        self._ui.GlobalMapPubCheckBox.toggled.connect(self.on_GlobalMapPubCheckBox_toggled)
        # Track 设置
        self._ui.TrackSelector.currentIndexChanged.connect(self.on_TrackSelector_currentIndexChanged)
        self._ui.TrackSelectorRefreshButton.clicked.connect(self.on_TrackSelectorRefreshButton_clicked)
        # ROS2 话题
        # /sense_cone_bbox
        self._ui.SenseConeBBoxCheckBox.toggled.connect(self.on_SenseConeBBoxCheckBox_toggled)
        self._ui.SenseConeBBoxPubRateSpinBox.valueChanged.connect(self.on_SenseConeBBoxPubRateSpinBox_valueChanged)
        self._ui.SenseConeBBoxPubModeComboBox.currentIndexChanged.connect(self.on_SenseConeBBoxPubModeComboBox_currentIndexChanged)
        # /INSOutput
        self._ui.INSOutputCheckBox.toggled.connect(self.on_INSOutputCheckBox_toggled)
        self._ui.INSOutputPubRateSpinBox.valueChanged.connect(self.on_INSOutputPubRateSpinBox_valueChanged)
        self._ui.INSOutputPubModeComboBox.currentIndexChanged.connect(self.on_INSOutputPubModeComboBox_currentIndexChanged)
        # /current_pose
        self._ui.CurrentPoseCheckBox.toggled.connect(self.on_CurrentPoseCheckBox_toggled)
        self._ui.CurrentPosePubRateSpinBox.valueChanged.connect(self.on_CurrentPosePubRateSpinBox_valueChanged)
        self._ui.CurrentPosePubModeComboBox.currentIndexChanged.connect(self.on_CurrentPosePubModeComboBox_currentIndexChanged)
        # /lidar_output
        self._ui.LidarOutputCheckBox.toggled.connect(self.on_LidarOutputCheckBox_toggled)
        self._ui.LidarOutputPubRateSpinBox.valueChanged.connect(self.on_LidarOutputPubRateSpinBox_valueChanged)
        self._ui.LidarOutputPubModeComboBox.currentIndexChanged.connect(self.on_LidarOutputPubModeComboBox_currentIndexChanged)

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
        """将 config.yaml 的内容加载到 GUI 上"""
        # 首先读取配置文件，得到一个字典
        start_config = self.read_yaml(self.start_config_path)

        # ============= 加载 Gazebo Log 设置 =============
        gazebo_log = start_config.get('gazebo_log', False)
        self._ui.GazeboLogCheckBox.setChecked(gazebo_log)

        # ============= 加载 Gazebo 自动运行设置 =============
        gazebo_auto_run = start_config.get('gazebo_auto_run', False)
        self._ui.GazeboAutoRunCheckBox.setChecked(gazebo_auto_run)

        # ============= 加载 Terminal Log Output 设置 =============
        terminal_log_output = start_config.get('terminal_log_output', False)
        self._ui.TerminalLogOutputCheckBox.setChecked(terminal_log_output)

        # ============= 加载 Control Snapshot 设置 =============
        control_snapshot = start_config.get('control_snapshot', False)
        self._ui.ControlSnapshotCheckBox.setChecked(control_snapshot)

        # ============= 加载执行器命令延迟设置（launch.yaml 存秒，UI 显示毫秒） =============
        command_delay = start_config.get('command_delay', 0.0)
        self._ui.ControllerDelaySpinBox.setValue(int(round(command_delay * 1000.0)))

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

        # ============= 加载 Foxglove Bridge 设置 =============
        foxglove_bridge = start_config.get('foxglove_bridge', False)
        self._ui.FoxgloveBridgeCheckBox.setChecked(foxglove_bridge)

        # ============= 加载 Final Waypoints Sub Node 设置 =============
        final_waypoints_sub_node = start_config.get('final_waypoints_sub_node', False)
        self._ui.FinalWaypointsSubNodeCheckBox.setChecked(final_waypoints_sub_node)

        # ============= 加载 ECU_msg 自动发布设置 =============
        auto_res_go = start_config.get('ros_topics', {}).get('/ECU_msg', {}).get('enabled', False)
        self._ui.AutoResGoCheckBox.setChecked(auto_res_go)

        # ============= 加载话题设置 =============
        ros_topics = start_config.get('ros_topics', {})
        self._ui.SenseConeBBoxCheckBox.setChecked(ros_topics.get('/sense_cone_bbox', False).get('enabled', False))
        self._ui.SenseConeBBoxPubModeComboBox.setCurrentText(ros_topics.get('/sense_cone_bbox', {}).get('pub_mode', 'Timer'))
        self._ui.SenseConeBBoxPubRateSpinBox.setValue(ros_topics.get('/sense_cone_bbox', {}).get('pub_rate', 10))
        self._ui.INSOutputCheckBox.setChecked(ros_topics.get('/INSOutput', False).get('enabled', False))
        self._ui.INSOutputPubModeComboBox.setCurrentText(ros_topics.get('/INSOutput', {}).get('pub_mode', 'Timer'))
        self._ui.INSOutputPubRateSpinBox.setValue(ros_topics.get('/INSOutput', {}).get('pub_rate', 10))
        self._ui.CurrentPoseCheckBox.setChecked(ros_topics.get('/current_pose', False).get('enabled', False))
        self._ui.CurrentPosePubModeComboBox.setCurrentText(ros_topics.get('/current_pose', {}).get('pub_mode', 'Timer'))
        self._ui.CurrentPosePubRateSpinBox.setValue(ros_topics.get('/current_pose', {}).get('pub_rate', 10))
        self._ui.LidarOutputCheckBox.setChecked(ros_topics.get('/lidar_output', False).get('enabled', False))
        self._ui.LidarOutputPubModeComboBox.setCurrentText(ros_topics.get('/lidar_output', {}).get('pub_mode', 'Timer'))
        self._ui.LidarOutputPubRateSpinBox.setValue(ros_topics.get('/lidar_output', {}).get('pub_rate', 10))

        self._ui.GlobalMapPubCheckBox.setChecked(ros_topics.get('/core/global_map', False).get('enabled', False))

    def init_current_config(self):
        """根据 GUI 当前的设置初始化 current_config 字典"""
        track_config = self.get_selected_track_config()
        track_name = self.relative_file_to_track_name(self._ui.TrackSelector.currentText())

        start_pose_from_yaml = track_config.get('start_pose', {})
        self.terminal_log_output = self._ui.TerminalLogOutputCheckBox.isChecked()  # 记录当前 Terminal Log Output 的状态，供启动仿真时使用
        self.current_config = {
            'gazebo_log': self._ui.GazeboLogCheckBox.isChecked(),
            'gazebo_auto_run': self._ui.GazeboAutoRunCheckBox.isChecked(),
            'terminal_log_output': self._ui.TerminalLogOutputCheckBox.isChecked(),
            'foxglove_bridge': self._ui.FoxgloveBridgeCheckBox.isChecked(),
            'final_waypoints_sub_node': self._ui.FinalWaypointsSubNodeCheckBox.isChecked(),
            'command_delay': self._ui.ControllerDelaySpinBox.value() / 1000.0,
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
            'ros_topics': {
                '/sense_cone_bbox': {
                    'enabled': self._ui.SenseConeBBoxCheckBox.isChecked(),
                    'pub_mode': self._ui.SenseConeBBoxPubModeComboBox.currentText(),
                    'pub_rate': self._ui.SenseConeBBoxPubRateSpinBox.value()
                },
                '/INSOutput': {
                    'enabled': self._ui.INSOutputCheckBox.isChecked(),
                    'pub_mode': self._ui.INSOutputPubModeComboBox.currentText(),
                    'pub_rate': self._ui.INSOutputPubRateSpinBox.value()
                },
                '/current_pose': {
                    'enabled': self._ui.CurrentPoseCheckBox.isChecked(),
                    'pub_mode': self._ui.CurrentPosePubModeComboBox.currentText(),
                    'pub_rate': self._ui.CurrentPosePubRateSpinBox.value()
                },
                '/lidar_output': {
                    'enabled': self._ui.LidarOutputCheckBox.isChecked(),
                    'pub_mode': self._ui.LidarOutputPubModeComboBox.currentText(),
                    'pub_rate': self._ui.LidarOutputPubRateSpinBox.value()
                },
                '/ECU_msg': {
                    'enabled': self._ui.AutoResGoCheckBox.isChecked(),
                },
                '/core/global_map': {
                    'enabled': self._ui.GlobalMapPubCheckBox.isChecked(),
                }
            }
        }
        

    def init_plugin(self):
        """插件初始化"""
        # 设置对象名称
        self.setObjectName('HpsRqtLaunchPlugin')
        # 创建QWidget实例
        self._widget = QWidget()
        # 创建UI实例并设置到widget上
        self._ui = Ui_HRTPerceptionSimLaunch()
        self._ui.setupUi(self._widget)
        # 赛道缩略图渲染器
        self.track_viewer = TrackViewer(self._ui.TrackGraphicsView)
        # 将widget添加到用户界面
        self.context.add_widget(self._widget)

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
        # ROS2 话题发布模式下拉列表
        pub_mode_options = ["Trigger", "Timer"]
        self._ui.SenseConeBBoxPubModeComboBox.addItems(["Timer"])
        self._ui.INSOutputPubModeComboBox.addItems(pub_mode_options)
        self._ui.CurrentPosePubModeComboBox.addItems(pub_mode_options)
        self._ui.LidarOutputPubModeComboBox.addItems(["Timer"])

    def save_settings(self, plugin_settings, instance_settings):
        """Save all widget states to instance_settings for rqt perspective persistence."""
        ui = self._ui

        # Top-level checkboxes
        instance_settings.set_value('widgets/gazebo_log', ui.GazeboLogCheckBox.isChecked())
        instance_settings.set_value('widgets/gazebo_auto_run', ui.GazeboAutoRunCheckBox.isChecked())
        instance_settings.set_value('widgets/terminal_log_output', ui.TerminalLogOutputCheckBox.isChecked())
        instance_settings.set_value('widgets/control_snapshot', ui.ControlSnapshotCheckBox.isChecked())
        instance_settings.set_value('widgets/command_delay', ui.ControllerDelaySpinBox.value())
        instance_settings.set_value('widgets/foxglove_bridge', ui.FoxgloveBridgeCheckBox.isChecked())
        instance_settings.set_value('widgets/final_waypoints_sub_node', ui.FinalWaypointsSubNodeCheckBox.isChecked())
        instance_settings.set_value('widgets/auto_res_go', ui.AutoResGoCheckBox.isChecked())
        instance_settings.set_value('widgets/global_map_pub', ui.GlobalMapPubCheckBox.isChecked())

        # ROS topic widgets — triplets (CheckBox + PubRateSpinBox + PubModeComboBox)
        instance_settings.set_value('widgets/ros_topics/sense_cone_bbox/enabled', ui.SenseConeBBoxCheckBox.isChecked())
        instance_settings.set_value('widgets/ros_topics/sense_cone_bbox/pub_rate', ui.SenseConeBBoxPubRateSpinBox.value())
        instance_settings.set_value('widgets/ros_topics/sense_cone_bbox/pub_mode', ui.SenseConeBBoxPubModeComboBox.currentText())

        instance_settings.set_value('widgets/ros_topics/INSOutput/enabled', ui.INSOutputCheckBox.isChecked())
        instance_settings.set_value('widgets/ros_topics/INSOutput/pub_rate', ui.INSOutputPubRateSpinBox.value())
        instance_settings.set_value('widgets/ros_topics/INSOutput/pub_mode', ui.INSOutputPubModeComboBox.currentText())

        instance_settings.set_value('widgets/ros_topics/current_pose/enabled', ui.CurrentPoseCheckBox.isChecked())
        instance_settings.set_value('widgets/ros_topics/current_pose/pub_rate', ui.CurrentPosePubRateSpinBox.value())
        instance_settings.set_value('widgets/ros_topics/current_pose/pub_mode', ui.CurrentPosePubModeComboBox.currentText())

        instance_settings.set_value('widgets/ros_topics/lidar_output/enabled', ui.LidarOutputCheckBox.isChecked())
        instance_settings.set_value('widgets/ros_topics/lidar_output/pub_rate', ui.LidarOutputPubRateSpinBox.value())
        instance_settings.set_value('widgets/ros_topics/lidar_output/pub_mode', ui.LidarOutputPubModeComboBox.currentText())

        # ROS topic singles (checkbox-only, no pub_rate or pub_mode)
        instance_settings.set_value('widgets/ros_topics/ECU_msg/enabled', ui.AutoResGoCheckBox.isChecked())
        instance_settings.set_value('widgets/ros_topics/global_map/enabled', ui.GlobalMapPubCheckBox.isChecked())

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
                    # Migrate top-level bools
                    for key in ['gazebo_log', 'gazebo_auto_run', 'foxglove_bridge', 'final_waypoints_sub_node',
                                'terminal_log_output', 'control_snapshot']:
                        if key in launch_config:
                            instance_settings.set_value(f'widgets/{key}', launch_config[key])

                    # Migrate command delay（launch.yaml 存秒，UI/QSettings 存毫秒）
                    if 'command_delay' in launch_config:
                        instance_settings.set_value('widgets/command_delay', float(launch_config['command_delay']) * 1000.0)

                    # Migrate track name
                    if 'track' in launch_config and 'name' in launch_config['track']:
                        instance_settings.set_value('widgets/track/name', launch_config['track']['name'])

                    # Migrate ROS topics
                    if 'ros_topics' in launch_config:
                        for topic_name, topic_config in launch_config['ros_topics'].items():
                            # Normalize topic name: /sense_cone_bbox → sense_cone_bbox
                            clean_name = topic_name.strip('/').replace('/', '_')
                            if 'enabled' in topic_config:
                                instance_settings.set_value(f'widgets/ros_topics/{clean_name}/enabled', topic_config['enabled'])
                            if 'pub_mode' in topic_config:
                                instance_settings.set_value(f'widgets/ros_topics/{clean_name}/pub_mode', topic_config['pub_mode'])
                            if 'pub_rate' in topic_config:
                                instance_settings.set_value(f'widgets/ros_topics/{clean_name}/pub_rate', topic_config['pub_rate'])
            except Exception:
                pass  # Migration failure is non-fatal

        # Step B: Restore widget states with start.yaml fallback
        start = getattr(self, 'start_config', {})
        ros_defaults = start.get('ros_topics', {})
        ui = self._ui

        # Top-level checkboxes
        ui.GazeboLogCheckBox.setChecked(
            self._coerce_bool(instance_settings.value('widgets/gazebo_log', start.get('gazebo_log', False))))
        ui.GazeboAutoRunCheckBox.setChecked(
            self._coerce_bool(instance_settings.value('widgets/gazebo_auto_run', start.get('gazebo_auto_run', False))))
        ui.TerminalLogOutputCheckBox.setChecked(
            self._coerce_bool(instance_settings.value('widgets/terminal_log_output', start.get('terminal_log_output', False))))
        ui.ControlSnapshotCheckBox.setChecked(
            self._coerce_bool(instance_settings.value('widgets/control_snapshot', start.get('control_snapshot', False))))
        ui.ControllerDelaySpinBox.setValue(
            int(round(float(instance_settings.value('widgets/command_delay', start.get('command_delay', 0.0) * 1000.0)))))
        ui.FoxgloveBridgeCheckBox.setChecked(
            self._coerce_bool(instance_settings.value('widgets/foxglove_bridge', start.get('foxglove_bridge', False))))
        ui.FinalWaypointsSubNodeCheckBox.setChecked(
            self._coerce_bool(instance_settings.value('widgets/final_waypoints_sub_node', start.get('final_waypoints_sub_node', False))))

        ui.AutoResGoCheckBox.setChecked(
            self._coerce_bool(instance_settings.value('widgets/auto_res_go', False)))
        ui.GlobalMapPubCheckBox.setChecked(
            self._coerce_bool(instance_settings.value('widgets/global_map_pub', False)))

        # ROS topic widgets — match the key names used in save_settings
        # sense_cone_bbox
        topic = ros_defaults.get('/sense_cone_bbox', {})
        ui.SenseConeBBoxCheckBox.setChecked(
            self._coerce_bool(instance_settings.value('widgets/ros_topics/sense_cone_bbox/enabled', topic.get('enabled', False))))
        ui.SenseConeBBoxPubRateSpinBox.setValue(
            int(instance_settings.value('widgets/ros_topics/sense_cone_bbox/pub_rate', topic.get('pub_rate', 10))))
        ui.SenseConeBBoxPubModeComboBox.setCurrentText(
            str(instance_settings.value('widgets/ros_topics/sense_cone_bbox/pub_mode', topic.get('pub_mode', 'Timer'))))

        # INSOutput
        topic = ros_defaults.get('/INSOutput', {})
        ui.INSOutputCheckBox.setChecked(
            self._coerce_bool(instance_settings.value('widgets/ros_topics/INSOutput/enabled', topic.get('enabled', False))))
        ui.INSOutputPubRateSpinBox.setValue(
            int(instance_settings.value('widgets/ros_topics/INSOutput/pub_rate', topic.get('pub_rate', 10))))
        ui.INSOutputPubModeComboBox.setCurrentText(
            str(instance_settings.value('widgets/ros_topics/INSOutput/pub_mode', topic.get('pub_mode', 'Timer'))))

        # current_pose
        topic = ros_defaults.get('/current_pose', {})
        ui.CurrentPoseCheckBox.setChecked(
            self._coerce_bool(instance_settings.value('widgets/ros_topics/current_pose/enabled', topic.get('enabled', False))))
        ui.CurrentPosePubRateSpinBox.setValue(
            int(instance_settings.value('widgets/ros_topics/current_pose/pub_rate', topic.get('pub_rate', 10))))
        ui.CurrentPosePubModeComboBox.setCurrentText(
            str(instance_settings.value('widgets/ros_topics/current_pose/pub_mode', topic.get('pub_mode', 'Timer'))))

        # lidar_output
        topic = ros_defaults.get('/lidar_output', {})
        ui.LidarOutputCheckBox.setChecked(
            self._coerce_bool(instance_settings.value('widgets/ros_topics/lidar_output/enabled', topic.get('enabled', False))))
        ui.LidarOutputPubRateSpinBox.setValue(
            int(instance_settings.value('widgets/ros_topics/lidar_output/pub_rate', topic.get('pub_rate', 10))))
        ui.LidarOutputPubModeComboBox.setCurrentText(
            str(instance_settings.value('widgets/ros_topics/lidar_output/pub_mode', topic.get('pub_mode', 'Timer'))))

        # ECU_msg (AutoResGo)
        topic = ros_defaults.get('/ECU_msg', {})
        ui.AutoResGoCheckBox.setChecked(
            self._coerce_bool(instance_settings.value('widgets/ros_topics/ECU_msg/enabled', topic.get('enabled', False))))

        # global_map
        topic = ros_defaults.get('/core/global_map', {})
        ui.GlobalMapPubCheckBox.setChecked(
            self._coerce_bool(instance_settings.value('widgets/ros_topics/global_map/enabled', topic.get('enabled', False))))

        # Track selector
        start_track = start.get('track', {}).get('name', '')
        saved_track = str(instance_settings.value('widgets/track/name', start_track))
        if saved_track.endswith('.yaml'):
            # 兼容旧版 rqt 缓存（YAML 中间层时代的条目）
            saved_track = saved_track[:-len('.yaml')] + TRACK_FILE_SUFFIX
        ui.TrackSelector.setCurrentText(saved_track)

    # ======================== GUI 回调 =========================
    # 回调函数命名规范：on_<组件名>_<事件名>
    
    def on_GazeboLogCheckBox_toggled(self, checked):
        """处理 Gazebo Log 复选框切换事件的回调函数"""
        self.current_config['gazebo_log'] = checked

    def on_GazeboAutoRunCheckBox_toggled(self, checked):
        """处理 Gazebo 自动运行复选框切换事件的回调函数"""
        self.current_config['gazebo_auto_run'] = checked

    def on_TerminalLogOutputCheckBox_toggled(self, checked):
        """处理 Terminal Log Output 复选框切换事件的回调函数"""
        self.current_config['terminal_log_output'] = checked
        self.terminal_log_output = checked

    def on_ControlSnapshotCheckBox_toggled(self, checked):
        """处理 Control Snapshot 复选框切换事件的回调函数"""
        self.current_config['control_snapshot'] = checked

    def on_ControllerDelaySpinBox_valueChanged(self, value):
        """处理执行器命令延迟数值变化事件的回调函数（UI 单位 ms，落盘 launch.yaml 为秒）"""
        self.current_config['command_delay'] = value / 1000.0

    def on_StartSimulation_clicked(self):
        """处理start按钮点击事件的回调函数"""
        self.save_config_to_yaml(self.hps_core_config_path)
        # 启动 Gazebo 仿真（通过 subprocess 启动 ros2 launch 命令）
        try:
            command = f"ros2 launch hps_core hps_core.launch.py "
            if self.terminal_log_output:
                # 使用 HPS_LOG_DIR
                log_dir = os.path.join(os.getenv('HPS_LOG_DIR'), 'terminal_logs')
                os.makedirs(log_dir, exist_ok=True)

                timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
                log_file_name = f'terminal_{timestamp}.log'
                log_file_path = os.path.join(log_dir, log_file_name)

                command += f"|& tee {shlex.quote(log_file_path)}"
            subprocess.Popen(command, shell=True, executable='/bin/bash', stdin=None, stdout=None, stderr=None, start_new_session=True)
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
    
    def on_FoxgloveBridgeCheckBox_toggled(self, checked):
        """处理 Foxglove Bridge 复选框切换事件的回调函数"""
        self.current_config['foxglove_bridge'] = checked

    def on_FinalWaypointsSubNodeCheckBox_toggled(self, checked):
        """处理 Final Waypoints Sub Node 复选框切换事件的回调函数"""
        self.current_config['final_waypoints_sub_node'] = checked

    def on_AutoResGoCheckBox_toggled(self, checked):
        """处理自动发布 ECU_msg 的复选框切换事件的回调函数"""
        self.current_config['ros_topics']['/ECU_msg']['enabled'] = checked

    def on_SenseConeBBoxCheckBox_toggled(self, checked):
        """处理 /sense_cone_bbox 话题开关切换事件的回调函数"""
        self.current_config['ros_topics']['/sense_cone_bbox']['enabled'] = checked

    def on_SenseConeBBoxPubRateSpinBox_valueChanged(self, value):
        """处理 /sense_cone_bbox 发布频率数值变化事件的回调函数"""
        self.current_config['ros_topics']['/sense_cone_bbox']['pub_rate'] = value

    def on_SenseConeBBoxPubModeComboBox_currentIndexChanged(self, index):
        """处理 /sense_cone_bbox 发布模式变化事件的回调函数"""
        mode = self._ui.SenseConeBBoxPubModeComboBox.currentText()
        self.current_config['ros_topics']['/sense_cone_bbox']['pub_mode'] = mode

    def on_INSOutputCheckBox_toggled(self, checked):
        """处理 /INSOutput 话题开关切换事件的回调函数"""
        self.current_config['ros_topics']['/INSOutput']['enabled'] = checked

    def on_INSOutputPubRateSpinBox_valueChanged(self, value):
        """处理 /INSOutput 发布频率数值变化事件的回调函数"""
        self.current_config['ros_topics']['/INSOutput']['pub_rate'] = value

    def on_INSOutputPubModeComboBox_currentIndexChanged(self, index):
        """处理 /INSOutput 发布模式变化事件的回调函数"""
        mode = self._ui.INSOutputPubModeComboBox.currentText()
        self.current_config['ros_topics']['/INSOutput']['pub_mode'] = mode

    def on_CurrentPoseCheckBox_toggled(self, checked):
        """处理 /current_pose 话题开关切换事件的回调函数"""
        self.current_config['ros_topics']['/current_pose']['enabled'] = checked

    def on_CurrentPosePubRateSpinBox_valueChanged(self, value):
        """处理 /current_pose 发布频率数值变化事件的回调函数"""
        self.current_config['ros_topics']['/current_pose']['pub_rate'] = value

    def on_CurrentPosePubModeComboBox_currentIndexChanged(self, index):
        """处理 /current_pose 发布模式变化事件的回调函数"""
        mode = self._ui.CurrentPosePubModeComboBox.currentText()
        self.current_config['ros_topics']['/current_pose']['pub_mode'] = mode

    def on_LidarOutputCheckBox_toggled(self, checked):
        """处理 /lidar_output 话题开关切换事件的回调函数"""
        self.current_config['ros_topics']['/lidar_output']['enabled'] = checked

    def on_LidarOutputPubRateSpinBox_valueChanged(self, value):
        """处理 /lidar_output 发布频率数值变化事件的回调函数"""
        self.current_config['ros_topics']['/lidar_output']['pub_rate'] = value

    def on_LidarOutputPubModeComboBox_currentIndexChanged(self, index):
        """处理 /lidar_output 发布模式变化事件的回调函数"""
        mode = self._ui.LidarOutputPubModeComboBox.currentText()
        self.current_config['ros_topics']['/lidar_output']['pub_mode'] = mode

    def on_GlobalMapPubCheckBox_toggled(self, checked):
        """处理 /core/global_map 话题开关切换事件的回调函数"""
        self.current_config['ros_topics']['/core/global_map']['enabled'] = checked
    # ==========================================================
