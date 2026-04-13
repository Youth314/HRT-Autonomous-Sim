import os
import yaml
import json
import copy
import subprocess

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from ament_index_python.packages import get_package_share_directory

from python_qt_binding.QtWidgets import QWidget
from qt_gui.plugin import Plugin

# 导入pyuic生成的UI类
from hps_rqt_control.ui.hps_control_ui import Ui_HPSControl

class HpsRqtControlPlugin(Plugin):
    def __init__(self, context):
        """插件初始化函数"""
        super(HpsRqtControlPlugin, self).__init__(context)
        self.context = context
        
        self.node = context.node  # 获取 ROS2 节点实例

        # 初始化 rqt 插件
        self.init_plugin()
        # 初始化路径配置 
        self.init_config()
        # 初始化 ROS2 发布器、订阅器等
        self.init_ros()

        # 连接信号和槽
        self.connect_signals()
    
    def connect_signals(self):
        """连接信号和槽的函数"""
        self._ui.ResetButton.clicked.connect(self.on_ResetButton_clicked)
        self._ui.GoButton.clicked.connect(self.on_GoButton_clicked)
        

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

    def init_plugin(self):
        """插件初始化"""
        # 设置对象名称
        self.setObjectName('HPSControl')
        # 创建QWidget实例
        self._widget = QWidget()
        # 创建UI实例并设置到widget上
        self._ui = Ui_HPSControl()
        self._ui.setupUi(self._widget)
        # 将widget添加到用户界面
        self.context.add_widget(self._widget)

    # 配置初始化
    def init_config(self):
        """路径配置初始化（通过 ROS2 install 目录自动查找）"""
        try:
            # 获取本包的 install 路径
            package_share_dir = get_package_share_directory('hps_rqt_control')
            self.start_config_path = os.path.join(package_share_dir, 'config', 'start.yaml')
        except Exception as e:
            print(f'[ERROR] 获取 hps_rqt_control 包路径失败: {e}', flush=True)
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

    # ROS2 初始化
    def init_all_publishers(self):
        """ROS2 发布器初始化"""
        self.racecar_event_publisher = self.node.create_publisher(String, '/core/racecar_event', 10)
        
    def init_all_subscribers(self):
        """ROS2 订阅器初始化"""
        self.racecar_state_subscription = self.node.create_subscription(String, '/core/racecar_state', self.on_racecar_state_msg, 10)

    def init_ros(self):
        """ROS2 初始化（发布器、订阅器等）"""
        self.init_all_publishers()
        self.init_all_subscribers()

    # ======================== 辅助函数 ========================
    def save_config_to_msg(self, msg, config):
        """
        将配置字典保存到 ROS2 消息（读取 msg 字段，将 config 中有的字段设置进去）
        务必在 publish 之前调用这个函数，确保消息中的字段都是最新的配置值（实际上使用封装好的 publish 就可以了）
        """
        # 获取消 msg 的字段和类型
        fields = msg.get_fields_and_field_types()

        for key, value in config.items():
            # 只有当 msg 中有这个字段时才设置
            if key not in fields:
                continue

            field_type = fields[key]
            
            try:
                # 将配置值的类型转换为 msg 字段的类型
                converted_value = self.dict_to_msg(field_type, value)
                # 设置到 msg 中
                setattr(msg, key, converted_value)
            except Exception as e:
                print(f"[ERROR] 字段 {key} 类型错误: {e}")
                
        return msg
    
    def dict_to_msg(self, field_type, value):
        """
        将字典的值转换为 msg 字段类型的值
        即按 msg 字段类型（field_type）解析字典中的值（value），并返回转换后的值
        当前支持的类型包括：float、int、string、bool 等基本类型，后续可以根据需要添加对数组、嵌套消息等复杂类型的支持
        """
        if field_type in ['double', 'float']:
            return float(value)
        
        if field_type in ['int8', 'uint8', 'int16', 'uint16', 'int32', 'uint32', 'int64', 'uint64']:
            return int(value)
        
        if field_type == 'string':
            return str(value)
        
        if field_type in ['bool', 'boolean']:
            return bool(value)
        
        else:
            raise ValueError(f"Unsupported field type: {field_type}")
    
    def publish(self, publisher, config):
        """发布消息的辅助函数"""
        # 创建一个 msg
        msg = publisher.msg_type()
        # 将当前配置字典存到 msg 中
        msg = self.save_config_to_msg(msg, config)
        # 发布
        publisher.publish(msg)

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
    
    def on_ResetButton_clicked(self):
        """处理 Reset 按钮点击事件的回调函数"""
        reset_msg = String()
        reset_msg.data = "RESET"
        self.racecar_event_publisher.publish(reset_msg)
    
    def on_GoButton_clicked(self):
        """处理 Go 按钮点击事件的回调函数"""
        go_msg = String()
        go_msg.data = "START"
        self.racecar_event_publisher.publish(go_msg)

    # ========================= ROS2 订阅回调 =========================

    def on_racecar_state_msg(self, msg):
        """处理 /core/racecar_state 话题消息的回调函数"""
        # 根据小车状态消息更新 Go 和 Reset 按钮的可用性
        if msg.data == "READY":
            self._ui.GoButton.setEnabled(True)
        else:
            self._ui.GoButton.setEnabled(False)

        if msg.data in ["EBS", "COMPLETED", "DRIVING"]:
            self._ui.ResetButton.setEnabled(True)
        else:
            self._ui.ResetButton.setEnabled(False)

        # 控制台上显示当前小车状态
        self._ui.CurrentRacecarState.setText(f"{msg.data}")

    # ==========================================================

    def shutdown_plugin(self):
        """插件关闭时的清理工作"""

