from std_msgs.msg import Int32, String
from autoware_msgs.msg import Command
from has_msgs.msg import RacecarStateInfo

from python_qt_binding.QtCore import QObject, QTimer, Signal, Qt
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time

from has_rqt_launch.config_specs import nested_get


class _UiSignalBridge(QObject):
    """用于将 ROS 回调线程中的事件安全转发到 Qt 主线程。"""
    racecar_state_signal = Signal(str, object)  # (状态名, 状态切换时刻 stamp)
    lap_signal = Signal(int)


class ControlPanelMixin:
    """运行控制侧逻辑：命令发布、滑条同步、车辆状态显示。"""

    # ========================= 初始化 =========================

    def init_control_panel(self):
        """控制面板初始化：ROS 节点、发布器/订阅器、命令定时器与 UI 默认值同步。"""
        self.node = self.context.node  # 获取 ROS2 节点实例

        # rqt 共享节点的时钟默认是系统时间；计时/时间戳需要与仿真时间轴对齐，
        # 显式按 launch.yaml 的 use_sim_time 统一基准（use_sim_time=true 时走 /clock）。
        launch_config = self.read_yaml(getattr(self, 'has_core_config_path', '')) or {}
        use_sim_time = bool(nested_get(launch_config, 'use_sim_time', True))
        self.node.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, use_sim_time)])

        self.command_pub_rate = 10.0  # 发布频率
        self.should_publish_command = False  # 是否应该发布命令的标志
        self.command_timer = None  # 仅在启用控制器时创建 ROS2 定时器
        self.current_command = {  # 当前命令的字典，包含速度和角速度等信息
            'speed': 0.0,
            'angular': 0.0,
        }
        self.max_speed = 1.0
        self.min_speed = -1.0
        self.max_angular = 1.0
        self.min_angular = -1.0

        self._ui_signal_bridge = _UiSignalBridge()
        self._ui_signal_bridge.racecar_state_signal.connect(
            self._on_racecar_state_ui,
            Qt.QueuedConnection,
        )
        self._ui_signal_bridge.lap_signal.connect(
            self._on_lap_ui,
            Qt.QueuedConnection,
        )
        self._init_state_from_ui_defaults()
        # 仿真未启动（尚未收到 /core/racecar_state 消息）时禁用状态控制按钮；
        # 收到状态消息后由 _on_racecar_state_ui 按状态联动（GO: READY / RESET: DRIVING|EBS|COMPLETED / EBS: DRIVING）
        self._ui.GoButton.setEnabled(False)
        self._ui.ResetButton.setEnabled(False)
        self._ui.EBSButton.setEnabled(False)

        # 圈数显示：初始 0，随后由 /sim/racecar_lap 话题驱动（插件侧唯一计数源）
        self._current_lap = 0
        self._update_lap_display()

        # 用时统计（TimeUsedLabel）：GO（进入 DRIVING）开始计时，RESET（INITIALIZING）
        # 清零，完赛/EBS 冻结；时间轴 = 仿真时间（use_sim_time，暂停即冻结）。
        # 起点取状态切换时刻（info 消息 stamp），不是按钮点击时刻（更贴近"车实际起步"）。
        self._timing = False
        self._started_at = None  # rclpy Time（进入 DRIVING 的切换时刻）
        self._display_elapsed = 0.0  # 冻结状态下的显示值（秒）
        self._time_timer = QTimer()  # 200ms 周期刷新显示（Qt 定时器，UI 线程）
        self._time_timer.timeout.connect(self._update_time_display)
        self._time_timer.start(200)
        self._update_time_display()

        # 初始化 ROS2 发布器、订阅器等
        self.init_ros()

    # ROS2 初始化
    def init_all_publishers(self):
        """ROS2 发布器初始化"""
        self.racecar_event_publisher = self.node.create_publisher(String, '/core/racecar_event', 10)
        self.command_publisher = self.node.create_publisher(Command, '/command', 10)

    def init_all_subscribers(self):
        """ROS2 订阅器初始化"""
        # 状态富消息（层内话题，transient_local：打开面板即收到最新状态，
        # 无需等下一次状态切换；跨桥的状态名仍走 /core/racecar_state: String）
        state_info_qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.racecar_state_subscription = self.node.create_subscription(
            RacecarStateInfo, '/core/racecar_state/info', self.on_racecar_state_msg, state_info_qos)
        # 已完成圈数（插件在回绕变化/复位清零时发布，逐圈实时）
        self.lap_subscription = self.node.create_subscription(
            Int32, '/sim/racecar_lap', self.on_lap_msg, 10)

    def init_ros(self):
        """ROS2 初始化（发布器、订阅器等）"""
        self.init_all_publishers()
        self.init_all_subscribers()
        self._update_command_timer()

    # ======================== 命令发布 ========================

    def publish_command(self):
        """发布 Command 消息的函数"""
        if not self.should_publish_command:
            return
        command_msg = Command()
        command_msg.speed = self.current_command['speed']
        command_msg.angle = self.current_command['angular']
        self.command_publisher.publish(command_msg)

    def _update_command_timer(self):
        """根据 UI 中的频率更新 ROS2 命令发布定时器。"""
        if self.command_timer is not None:
            self.node.destroy_timer(self.command_timer)
            self.command_timer = None

        if (not self.should_publish_command) or self.command_pub_rate <= 0:
            return

        period_sec = 1.0 / self.command_pub_rate
        self.command_timer = self.node.create_timer(period_sec, self.publish_command)

    # ======================== 滑条同步 ========================

    def _init_state_from_ui_defaults(self):
        """从 UI 默认值初始化内部状态，并同步控件显示。"""
        self.command_pub_rate = float(self._ui.CommandPubRateSpinBox.value())
        self.should_publish_command = bool(self._ui.UseControllerCheckBox.isChecked())

        self.min_speed = float(self._ui.MinSpeedDoubleSpinBox.value())
        self.max_speed = float(self._ui.MaxSpeedDoubleSpinBox.value())
        self.min_angular = float(self._ui.MinAngularDoubleSpinBox.value())
        self.max_angular = float(self._ui.MaxAngularDoubleSpinBox.value())

        self._sync_speed_controls(float(self._ui.CurrentSpeedDoubleSpinBox.value()))
        self._sync_angular_controls(float(self._ui.CurrentAngularDoubleSpinBox.value()))

    def _map_range(self, value, in_min, in_max, out_min, out_max, clamp=False, round_result=False):
        """将数值从一个区间映射到另一个区间。"""
        in_span = in_max - in_min
        if in_span == 0:
            return out_min
        ratio = (value - in_min) / in_span
        if clamp:
            ratio = max(0.0, min(1.0, ratio))
        mapped_value = out_min + ratio * (out_max - out_min)
        return int(round(mapped_value)) if round_result else mapped_value

    def _sync_control_pair(self, command_key, command_value, slider, spinbox, command_min, command_max):
        """同步滑条和当前值 spinbox，并更新 current_command。"""
        slider_value = self._map_range(
            command_value,
            command_min,
            command_max,
            slider.minimum(),
            slider.maximum(),
            clamp=True,
            round_result=True,
        )
        actual_value = self._map_range(
            slider_value,
            slider.minimum(),
            slider.maximum(),
            command_min,
            command_max,
        )

        self.current_command[command_key] = actual_value

        slider.blockSignals(True)
        spinbox.blockSignals(True)
        slider.setValue(slider_value)
        spinbox.setValue(actual_value)
        spinbox.blockSignals(False)
        slider.blockSignals(False)

    def get_current_speed(self):
        """获取当前速度值的函数"""
        slider = self._ui.SpeedVerticalSlider
        return self._map_range(
            slider.value(),
            slider.minimum(),
            slider.maximum(),
            self.min_speed,
            self.max_speed,
        )

    def get_current_angular(self):
        """获取当前角速度值的函数"""
        slider = self._ui.AngularHorizontalSlider
        return self._map_range(
            slider.value(),
            slider.minimum(),
            slider.maximum(),
            self.min_angular,
            self.max_angular,
        )

    def _sync_speed_controls(self, speed_value):
        self._sync_control_pair(
            'speed',
            speed_value,
            self._ui.SpeedVerticalSlider,
            self._ui.CurrentSpeedDoubleSpinBox,
            self.min_speed,
            self.max_speed,
        )

    def _sync_angular_controls(self, angular_value):
        self._sync_control_pair(
            'angular',
            angular_value,
            self._ui.AngularHorizontalSlider,
            self._ui.CurrentAngularDoubleSpinBox,
            self.min_angular,
            self.max_angular,
        )

    # ======================== 圈数显示（统计组框 CurrentLapLabel） ========================

    def _lap_total(self):
        """总共圈数：读 launch.yaml 的 vehicle_state.finish.lap_count（缺键/读取失败回退 1）。"""
        try:
            launch_config = self.read_yaml(getattr(self, 'has_core_config_path', '')) or {}
            return nested_get(launch_config, 'vehicle_state.finish.lap_count', 1)
        except Exception:
            return 1

    def _update_lap_display(self):
        """刷新「当前圈数：已跑/总共」显示。

        已跑圈数来自插件发布的 /sim/racecar_lap（逐圈实时，复位清零也由插件发 0）；
        lap_count <= 0（-1，不限圈/不完赛）时插件永不递增，保持 0/∞。
        """
        total = self._lap_total()
        if total > 0:
            self._ui.CurrentLapLabel.setText(f"当前圈数：{self._current_lap}/{total}")
        else:
            self._ui.CurrentLapLabel.setText("当前圈数：0/∞（不完赛）")

    # ======================== 信号接线 =========================

    def connect_control_signals(self):
        """连接控制面板的信号和槽"""
        self._ui.ResetButton.clicked.connect(self.on_ResetButton_clicked)
        self._ui.GoButton.clicked.connect(self.on_GoButton_clicked)
        self._ui.EBSButton.clicked.connect(self.on_EBSButton_clicked)
        # /command面板
        self._ui.CommandPubRateSpinBox.valueChanged.connect(self.on_CommandPubRateSpinBox_changed)
        self._ui.UseControllerCheckBox.toggled.connect(self.on_UseControllerCheckBox_toggled)
        # Angular
        self._ui.AngularHorizontalSlider.valueChanged.connect(self.on_AngularHorizontalSlider_changed)
        self._ui.CurrentAngularDoubleSpinBox.valueChanged.connect(self.on_CurrentAngularDoubleSpinBox_changed)
        self._ui.MaxAngularDoubleSpinBox.valueChanged.connect(self.on_MaxAngularDoubleSpinBox_changed)
        self._ui.MinAngularDoubleSpinBox.valueChanged.connect(self.on_MinAngularDoubleSpinBox_changed)
        self._ui.ResetAngularPushButton.clicked.connect(self.on_ResetAngularPushButton_clicked)
        # Speed
        self._ui.SpeedVerticalSlider.valueChanged.connect(self.on_SpeedVerticalSlider_changed)
        self._ui.CurrentSpeedDoubleSpinBox.valueChanged.connect(self.on_CurrentSpeedDoubleSpinBox_changed)
        self._ui.MinSpeedDoubleSpinBox.valueChanged.connect(self.on_MinSpeedDoubleSpinBox_changed)
        self._ui.MaxSpeedDoubleSpinBox.valueChanged.connect(self.on_MaxSpeedDoubleSpinBox_changed)
        self._ui.ResetSpeedPushButton.clicked.connect(self.on_ResetSpeedPushButton_clicked)

    # ======================== 控制回调 =========================
    # 回调函数命名规范：on_<组件名>_<事件名>

    # racecar_event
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

    def on_EBSButton_clicked(self):
        """处理 EBS 按钮点击事件的回调函数（手动触发紧急制动）"""
        ebs_msg = String()
        ebs_msg.data = "EBS_TRIGGERED"
        self.racecar_event_publisher.publish(ebs_msg)

    # /command 面板回调函数
    def on_CommandPubRateSpinBox_changed(self, value):
        """处理 Command 发布频率调整的回调函数"""
        self.command_pub_rate = value
        print(f'[DEBUG] Command 发布频率设置为: {self.command_pub_rate} Hz', flush=True)
        self._update_command_timer()

    def on_UseControllerCheckBox_toggled(self, checked):
        """处理是否使用控制器的复选框切换事件"""
        if checked:
            self.should_publish_command = True
        else:
            self.should_publish_command = False
        self._update_command_timer()

    def on_AngularHorizontalSlider_changed(self, value):
        self._sync_angular_controls(self.get_current_angular())

    def on_CurrentAngularDoubleSpinBox_changed(self, value):
        self._sync_angular_controls(value)

    def on_MaxAngularDoubleSpinBox_changed(self, value):
        self.max_angular = value
        self._sync_angular_controls(self.current_command['angular'])

    def on_MinAngularDoubleSpinBox_changed(self, value):
        self.min_angular = value
        self._sync_angular_controls(self.current_command['angular'])

    def on_ResetAngularPushButton_clicked(self):
        self._sync_angular_controls(0.0)

    def on_SpeedVerticalSlider_changed(self, value):
        self._sync_speed_controls(self.get_current_speed())

    def on_CurrentSpeedDoubleSpinBox_changed(self, value):
        self._sync_speed_controls(value)

    def on_MinSpeedDoubleSpinBox_changed(self, value):
        self.min_speed = value
        self._sync_speed_controls(self.current_command['speed'])

    def on_MaxSpeedDoubleSpinBox_changed(self, value):
        self.max_speed = value
        self._sync_speed_controls(self.current_command['speed'])

    def on_ResetSpeedPushButton_clicked(self):
        self._sync_speed_controls(0.0)

    # ======================== 车辆状态显示 =========================

    def on_racecar_state_msg(self, msg):
        """处理 /core/racecar_state/info 话题消息的回调函数（转发状态名 + 切换时刻）"""
        self._ui_signal_bridge.racecar_state_signal.emit(msg.state, msg.stamp)

    def on_lap_msg(self, msg):
        """处理 /sim/racecar_lap 话题消息的回调函数（已完成圈数，插件侧唯一计数源）"""
        self._ui_signal_bridge.lap_signal.emit(int(msg.data))

    def _on_lap_ui(self, lap):
        """在 Qt 主线程刷新圈数显示（已跑来自话题，总共来自 launch.yaml 配置）"""
        self._current_lap = lap
        self._update_lap_display()

    def _update_time_display(self):
        """按时钟刷新用时显示（200ms 周期；仿真暂停时 sim 时间冻结，计时自然停）。"""
        if self._timing and self._started_at is not None:
            now = self.node.get_clock().now()
            self._display_elapsed = (now - self._started_at).nanoseconds / 1e9
        self._ui.TimeUsedLabel.setText(f"用时：{self._display_elapsed:.2f} s")

    def _freeze_time_display(self):
        """停表并记录当前累计（进入 COMPLETED/EBS 时调用）。"""
        if self._started_at is not None:
            now = self.node.get_clock().now()
            self._display_elapsed = (now - self._started_at).nanoseconds / 1e9
        self._timing = False

    def _on_racecar_state_ui(self, racecar_state, stamp):
        """在 Qt 主线程更新与小车状态相关的界面（圈数显示由 /sim/racecar_lap 独立驱动）。"""
        # 用时统计：DRIVING 开始计时（stamp=切换时刻）；INITIALIZING（RESET/首启）清零；
        # COMPLETED/EBS 冻结；其余状态（UNLOADED/READY）不计时也不改动显示
        if racecar_state == "DRIVING":
            if self._started_at is None:
                self._started_at = Time.from_msg(stamp)
            self._timing = True
        elif racecar_state == "INITIALIZING":
            self._timing = False
            self._started_at = None
            self._display_elapsed = 0.0
            self._update_time_display()
        elif racecar_state in ("COMPLETED", "EBS"):
            self._freeze_time_display()
            self._update_time_display()

        # 根据小车状态消息更新 Go 和 Reset 按钮的可用性
        if racecar_state == "READY":
            self._ui.GoButton.setEnabled(True)
        else:
            self._ui.GoButton.setEnabled(False)

        if racecar_state in ["EBS", "COMPLETED", "DRIVING"]:
            self._ui.ResetButton.setEnabled(True)
        else:
            self._ui.ResetButton.setEnabled(False)

        # EBS 按钮仅在行驶中可用（手动触发紧急制动）
        self._ui.EBSButton.setEnabled(racecar_state == "DRIVING")

        # 控制台上显示当前小车状态
        self._ui.CurrentRacecarState.setText(f"{racecar_state}")
