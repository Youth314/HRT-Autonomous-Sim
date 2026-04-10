import os
import yaml
import json
import copy
import subprocess

import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory

from python_qt_binding.QtWidgets import QWidget
from qt_gui.plugin import Plugin

# 导入pyuic生成的UI类
from hps_rqt_launch.ui.hps_launch_ui import Ui_HRTPerceptionSimLaunch

class HpsRqtLaunchPlugin(Plugin):
    def __init__(self, context):
        """插件初始化函数"""
        super(HpsRqtLaunchPlugin, self).__init__(context)
        self.context = context
        
        self.current_config = {}  # 当前 GUI 配置字典

        self.track_config = {}  # 当前选择的赛道配置字典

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

        # 连接信号和槽
        self.connect_signals()
    
    def connect_signals(self):
        """连接信号和槽的函数"""
        self._ui.DebugModeCheckBox.toggled.connect(self.on_DebugModeCheckBox_toggled)
        self._ui.StartSimButton.clicked.connect(self.on_StartSimulation_clicked)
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

    def read_json(self, config_file_path):
        """通过文件名解析 JSON 配置文件，返回一个字典"""
        try:
            with open(config_file_path, 'r') as file:
                return json.load(file)
        except Exception as e:
            print(f'[ERROR] 解析 JSON 配置文件失败: {e}', flush=True)
            return {}
        
    def save_config_to_yaml(self, config_file_path):
        """将配置（字典）保存到yaml文件"""
        yaml.safe_dump(self.current_config, open(config_file_path, 'w'))
    
    def save_config_to_json(self, config_file_path):
        """将配置（字典）保存到json文件"""
        json.dump(self.current_config, open(config_file_path, 'w'), indent=4)

    # rqt 插件初始化
    def load_start_config_to_gui(self):
        """将 config.yaml 的内容加载到 GUI 上"""
        # 首先读取配置文件，得到一个字典
        start_config = self.read_yaml(self.start_config_path)

        # ============= 加载 Debug 模式设置 =============
        debug_mode = start_config.get('debug_mode', False)
        self._ui.DebugModeCheckBox.setChecked(debug_mode)

        # ============= 加载赛道列表 =============
        track = start_config.get('track', '')
        track_name = track.get('name', '')
        track_combo = self._ui.TrackSelector
        flag = False
        for i in range(track_combo.count()):
            if track_combo.itemText(i) == track_name:
                track_combo.setCurrentIndex(i)
                flag = True
                break
        # 如果没有找到对应项，设置为默认赛道（第一个）
        if not flag:
            print(f'[WARNING] 配置文件中的赛道 "{track_name}" 不在下拉列表中，已设置为默认赛道', flush=True)
            track_combo.setCurrentIndex(0)

    def init_current_config(self):
        """根据 GUI 当前的设置初始化 current_config 字典"""
        track_name = self._ui.TrackSelector.currentText()
        track_json_stem = track_name[:-6] if track_name.endswith('_track') else track_name
        track_json_name = track_json_stem + '.json'
        track_config = self.read_json(os.path.join(self.hps_core_tracks_dir, track_json_name))

        start_pose_from_json = track_config.get('start_pose', {})
        self.current_config = {
            'debug_mode': self._ui.DebugModeCheckBox.isChecked(),
            'track': {
                'name': track_name,
                'start_pose': {
                    'x': start_pose_from_json.get('x', 0.0),
                    'y': start_pose_from_json.get('y', 0.0),
                    'z': start_pose_from_json.get('z', 0.0),
                    'roll': start_pose_from_json.get('roll', 0.0),
                    'pitch': start_pose_from_json.get('pitch', 0.0),
                    'yaw': start_pose_from_json.get('yaw', 0.0),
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
        # 将widget添加到用户界面
        self.context.add_widget(self._widget)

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
            self.tracks_sdf_dir = os.path.join(hps_description_share_dir, 'models', 'tracks')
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
            # 获取 hps_core 包的 tracks 路径
            hps_core_share_dir = get_package_share_directory('hps_core')
            self.hps_core_tracks_dir = os.path.join(hps_core_share_dir, 'tracks')
        except Exception as e:
            print(f'[ERROR] 获取 hps_core 包路径失败: {e}', flush=True)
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
            for entry in os.listdir(directory):
                entry_path = os.path.join(directory, entry)
                if extension:
                    if os.path.isfile(entry_path) and entry.endswith(extension):
                        combo.addItem(entry)
                    elif os.path.isdir(entry_path):
                        combo.addItem(entry)
                else:
                    combo.addItem(entry)
        else:
            print(f'{name} 目录不存在: {directory}', flush=True)
        # 加载完成后恢复信号
        combo.blockSignals(False)
    
    def load_qcombo(self):
        """加载所有下拉列表"""
        self.load_files_to_qcombo("tracks", self.tracks_sdf_dir, self._ui.TrackSelector, ".json")

    # ======================== GUI 回调 =========================
    # 回调函数命名规范：on_<组件名>_<事件名>
    
    def on_DebugModeCheckBox_toggled(self, checked):
        """处理 Debug 模式复选框切换事件的回调函数"""
        self.current_config['debug_mode'] = checked
        self.save_config_to_yaml(self.hps_core_config_path)

    def on_StartSimulation_clicked(self):
        """处理start按钮点击事件的回调函数"""
        self.save_config_to_yaml(self.hps_core_config_path)
        # 日志输出文件路径
        log_file_path = os.path.join(os.getenv('HPS_WS_PATH'), 'sim.log')
        # 启动 Gazebo 仿真（通过 subprocess 启动 ros2 launch 命令）
        try:
            command = f"ros2 launch hps_core hps_core.launch.py "# |& tee {log_file_path}"
            subprocess.Popen(command, shell=True, executable='/bin/bash', stdin=None, stdout=None, stderr=None, start_new_session=True)
        except Exception as e:
            print(f'[ERROR] 仿真系统启动失败: {e}', flush=True)

    def on_TrackSelector_currentIndexChanged(self):
        """处理赛道选择下拉列表变化事件的回调函数"""
        print(f"[INFO] 选择赛道: {self._ui.TrackSelector.currentText()}", flush=True)
        # 设置赛道名
        self.current_config['track']['name'] = self._ui.TrackSelector.currentText()
        # 设置赛道配置中的赛车初始位姿（从对应的 track_config.json 文件中读取）
        track_name = self.current_config['track']['name']
        if track_name.endswith('_track'): # 去掉后缀 "_track"，得到纯赛道名
            track_name = track_name[:-6]
        track_json_name = track_name + '.json'
        track_config = self.read_json(os.path.join(self.hps_core_tracks_dir, track_json_name))
        self.current_config['track']['start_pose']['x'] = track_config['start_pose']['x']
        self.current_config['track']['start_pose']['y'] = track_config['start_pose']['y']
        self.current_config['track']['start_pose']['z'] = track_config['start_pose']['z']
        self.current_config['track']['start_pose']['roll'] = track_config['start_pose']['roll']
        self.current_config['track']['start_pose']['pitch'] = track_config['start_pose']['pitch']
        self.current_config['track']['start_pose']['yaw'] = track_config['start_pose']['yaw']

        self.save_config_to_yaml(self.hps_core_config_path)

    def on_TrackSelectorRefreshButton_clicked(self):
        """处理刷新赛道文件列表按钮点击事件的回调函数"""
        self.load_files_to_qcombo("Tracks", self.tracks_sdf_dir, self._ui.TrackSelector)
    
    # ==========================================================

    def shutdown_plugin(self):
        """插件关闭时的清理工作"""

