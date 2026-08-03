import os
import signal
import subprocess
import threading
import time
from datetime import datetime

from python_qt_binding.QtCore import Qt, QTimer
from python_qt_binding.QtGui import QColor, QPalette
from python_qt_binding.QtWidgets import QApplication, QWidget
from qt_gui.plugin import Plugin

# 导入pyuic生成的UI类
from hps_rqt_launch.ui.hps_launch_ui import Ui_HRTPerceptionSimLaunch

from hps_rqt_launch.track_viewer import TrackViewer
from hps_rqt_launch.config_controller import ConfigControllerMixin
from hps_rqt_launch.control_panel import ControlPanelMixin
from hps_rqt_launch.ui_style import apply_sim_status


class HpsRqtLaunchPlugin(ConfigControllerMixin, ControlPanelMixin, Plugin):
    # 停止升级间隔：SIGINT 后至少等待该秒数才允许升级到 SIGTERM。
    _STOP_GRACE_SECONDS = 5
    # 插件关闭时派生守护线程兜底 SIGKILL 的超时（用户已无法再点击升级）。
    _FORCE_KILL_TIMEOUT_SECONDS = 10

    def __init__(self, context):
        """插件初始化函数"""
        super(HpsRqtLaunchPlugin, self).__init__(context)
        self.context = context

        self.current_config = {}  # 当前 GUI 配置字典

        self.track_config = {}  # 当前选择赛道的配置字典（从对应的 *.track.json 文件中读取）

        # 仿真 launch 子进程句柄（StartSim 创建，StopSim / 插件关闭时使用）
        self.sim_process = None
        # 是否已发起过一次启动（区分初始"未启动"与运行结束后的"已停止"）
        self._sim_started = False

        # 停止升级状态：0=未发信号，1=SIGINT，2=SIGTERM，3=SIGKILL。
        self._stop_stage = 0
        self._stop_sent_at = None  # 最近一次发信号的单调时钟时刻

        # ==================== 配置侧初始化 ====================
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

        # ==================== 控制侧初始化 ====================
        self.init_control_panel()

        # 仿真进程轮询：检测启动/退出，同步 Start/Stop 按钮与状态标签
        self._sim_poll_timer = QTimer(self._widget)
        self._sim_poll_timer.timeout.connect(self._update_sim_controls)
        self._sim_poll_timer.start(1000)
        self._update_sim_controls()

        # 连接信号和槽（放在最后，避免初始化加载阶段触发回调）
        self.connect_signals()

    def connect_signals(self):
        """连接信号和槽的函数"""
        self.connect_config_signals()
        self.connect_control_signals()
        # 启动/停止仿真按钮
        self._ui.StartSimButton.clicked.connect(self.on_StartSimulation_clicked)
        self._ui.StopSimButton.clicked.connect(self.on_StopSimulation_clicked)

    # ========================= 初始化 =========================

    # rqt 插件初始化
    def init_plugin(self):
        """插件初始化"""
        # 设置对象名称
        self.setObjectName('HpsRqtLaunchPlugin')
        # 创建QWidget实例并设置到widget上
        self._widget = QWidget()
        # 创建UI实例并设置到widget上
        self._ui = Ui_HRTPerceptionSimLaunch()
        self._ui.setupUi(self._widget)
        # 加载主题样式（qdarkstyle dark，运行时经 pip 包加载）
        self._load_style_sheet()
        # 赛道缩略图渲染器
        self.track_viewer = TrackViewer(self._ui.TrackGraphicsView)
        # 将widget添加到用户界面
        self.context.add_widget(self._widget)
        # 覆盖 rqt 默认窗口标题（默认是 "<包名>__<插件名> - rqt"）
        self._widget.window().setWindowTitle('HPS Launcher')

    # 主题变体：Breeze 提供 dark / light / dark-blue / dark-cyan / light-blue 等，
    # 默认 dark-blue，可用 HPS_THEME 环境变量覆盖（如 HPS_THEME=light hps run）。
    DEFAULT_THEME = 'dark-blue'

    def _load_style_sheet(self):
        """加载 BreezeStyleSheets 主题并应用到整个 QApplication。

        主题资源已 vendor 在 hps_rqt_launch/vendor/（见该目录 LICENSE），
        编译资源模块在 import 时注册 :/ 前缀，再按主题名读 :/<theme>/stylesheet.qss。

        主题应用在 app 级而非插件 widget：
          - Breeze 的 QSS 含全局 QWidget 背景规则，widget 级应用时 rqt
            主窗口/dock 的裸背景仍是默认浅色，顶部/底部会出现白条；
          - 同时按主题明暗设置 app 的 QPalette，并让插件根 widget 绘制 QSS
            背景，保证未覆盖区域（主窗口背景、根 widget 自身）也是同色。
        """
        try:
            # 注册编译资源（:/breeze 前缀下包含各主题 stylesheet.qss 与图标）
            import hps_rqt_launch.vendor.breeze_pyqt5  # noqa: F401
            from python_qt_binding.QtCore import QFile, QIODevice, QTextStream

            theme = os.getenv('HPS_THEME', self.DEFAULT_THEME)
            qss_file = QFile(f':/{theme}/stylesheet.qss')
            if not qss_file.open(QIODevice.ReadOnly):
                print(f'[WARN] 主题 {theme} 不存在，回退到 {self.DEFAULT_THEME}。', flush=True)
                theme = self.DEFAULT_THEME
                qss_file = QFile(f':/{self.DEFAULT_THEME}/stylesheet.qss')
                qss_file.open(QIODevice.ReadOnly)
            style_sheet = QTextStream(qss_file).readAll()
            qss_file.close()
        except Exception as e:
            print(f'[WARN] 加载 Breeze 主题失败（{e}），使用默认样式。', flush=True)
            return

        app = QApplication.instance()
        app.setStyleSheet(style_sheet)

        # app 级 palette 跟随主题明暗：主窗口/裸背景走 QPalette，不用会留浅色底
        dark = theme.startswith('dark')
        palette = app.palette()
        base, text = ('#1e1e1e', '#eff0f1') if dark else ('#ffffff', '#1e1e1e')
        accent = '#3daee9'
        palette.setColor(QPalette.Window, QColor(base))
        palette.setColor(QPalette.WindowText, QColor(text))
        palette.setColor(QPalette.Base, QColor(base))
        palette.setColor(QPalette.AlternateBase, QColor(base))
        palette.setColor(QPalette.Text, QColor(text))
        palette.setColor(QPalette.Button, QColor(base))
        palette.setColor(QPalette.ButtonText, QColor(text))
        palette.setColor(QPalette.Highlight, QColor(accent))
        palette.setColor(QPalette.HighlightedText, QColor(text))
        app.setPalette(palette)

        # 插件根 widget 为裸 QWidget，需显式绘制 QSS 背景，否则透出主窗口底色
        self._widget.setAttribute(Qt.WA_StyledBackground, True)

    # ======================== GUI 回调 =========================

    def on_StartSimulation_clicked(self):
        """处理启动仿真按钮点击事件的回调函数"""
        if self.sim_process is not None and self.sim_process.poll() is None:
            print('[WARN] 仿真已在运行，请先停止。', flush=True)
            return

        self.save_config_to_yaml(self.hps_core_config_path)

        log_stream = None
        if self._ui.TerminalLogOutputCheckBox.isChecked():
            # 使用 HPS_LOG_DIR
            log_dir = os.path.join(os.getenv('HPS_LOG_DIR', ''), 'terminal_logs')
            os.makedirs(log_dir, exist_ok=True)

            timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
            log_file_path = os.path.join(log_dir, f'terminal_{timestamp}.log')
            try:
                log_stream = open(log_file_path, 'w')
            except OSError as e:
                print(f'[ERROR] 打开日志文件失败: {e}', flush=True)
                return
            print(f'[INFO] 仿真日志写入: {log_file_path}', flush=True)

        try:
            # 以新会话（进程组）方式启动 ros2 launch，便于 StopSim 通过 killpg 优雅关闭。
            # 不经过 shell，日志通过 stdout/stderr 重定向；HPS_LOG_DIR 等环境变量随 rqt 进程继承。
            self.sim_process = subprocess.Popen(
                ['ros2', 'launch', 'hps_core', 'hps_core.launch.py'],
                start_new_session=True,
                stdin=subprocess.DEVNULL,
                stdout=log_stream if log_stream else subprocess.DEVNULL,
                stderr=subprocess.STDOUT,
            )
        except Exception as e:
            print(f'[ERROR] 仿真系统启动失败: {e}', flush=True)
            self.sim_process = None
            if log_stream is not None:
                log_stream.close()
        else:
            # 新一次启动，复位停止升级状态
            self._stop_stage = 0
            self._stop_sent_at = None
            self._sim_started = True
        self._update_sim_controls()

    def on_StopSimulation_clicked(self):
        """处理停止仿真按钮点击事件的回调函数（三级升级：SIGINT → SIGTERM → SIGKILL）。"""
        proc = self.sim_process
        if proc is None or proc.poll() is not None:
            self.sim_process = None
            self._stop_stage = 0
            self._stop_sent_at = None
            print('[INFO] 仿真未在运行。', flush=True)
            self._update_sim_controls()
            return

        now = time.monotonic()
        grace_elapsed = (self._stop_sent_at is not None
                         and (now - self._stop_sent_at) >= self._STOP_GRACE_SECONDS)

        if self._stop_stage == 0:
            sig = signal.SIGINT
            self._stop_stage = 1
            self._stop_sent_at = now
            print('[INFO] 已发送 SIGINT，正在优雅停止仿真...', flush=True)
        elif self._stop_stage == 1:
            if not grace_elapsed:
                print(f'[INFO] 仍在优雅停止，{self._STOP_GRACE_SECONDS}s 后可再次点击强制结束。', flush=True)
                self._update_sim_controls()
                return
            sig = signal.SIGTERM
            self._stop_stage = 2
            self._stop_sent_at = now
            print('[WARN] 已升级为 SIGTERM...', flush=True)
        elif self._stop_stage == 2:
            sig = signal.SIGKILL
            self._stop_stage = 3
            self._stop_sent_at = now
            print('[WARN] 已升级为 SIGKILL 强制结束...', flush=True)
        else:  # self._stop_stage == 3
            sig = signal.SIGKILL
            print('[WARN] 再次发送 SIGKILL...', flush=True)

        try:
            # 向整个进程组发送信号：ros2 launch 收到后优雅关闭并终止所有子进程，
            # 各 ManagedNode 经 rclcpp 信号处理统一走 Stop() 清理，gz 靠 on_exit_shutdown 退出。
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            print('[WARN] 仿真进程组已不存在。', flush=True)
            self.sim_process = None
            self._stop_stage = 0
            self._stop_sent_at = None
        self._update_sim_controls()

    # ======================== 仿真状态管理 ========================

    def _update_sim_controls(self):
        """根据仿真进程存活状态同步 Start/Stop 按钮与状态标签。"""
        proc = self.sim_process
        running = proc is not None and proc.poll() is None
        if proc is not None and proc.poll() is not None:
            # 进程已退出，回收句柄并复位停止升级状态
            self.sim_process = None
            self._stop_stage = 0
            self._stop_sent_at = None

        self._ui.StartSimButton.setEnabled(not running)
        self._ui.StopSimButton.setEnabled(running)

        if not running:
            status_key = 'stopped' if self._sim_started else 'idle'
        elif self._stop_stage == 1:
            status_key = 'stopping'
        elif self._stop_stage == 2:
            status_key = 'stopping_term'
        elif self._stop_stage == 3:
            status_key = 'stopping_kill'
        else:
            status_key = 'running'
        apply_sim_status(self._ui.SimStatusLabel, status_key)

    def shutdown_plugin(self):
        """插件关闭时清理：若仿真仍在运行则优雅停止，并派生守护线程兜底 SIGKILL，避免孤儿进程。"""
        proc = self.sim_process
        if proc is not None and proc.poll() is None:
            try:
                os.killpg(proc.pid, signal.SIGINT)
                print('[INFO] 插件关闭，正在停止仿真...', flush=True)
            except ProcessLookupError:
                pass

            # 插件关闭后用户无法再点击升级，派生守护线程超时兜底 SIGKILL。
            pid = proc.pid

            def _force_kill():
                time.sleep(self._FORCE_KILL_TIMEOUT_SECONDS)
                try:
                    os.killpg(pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass

            threading.Thread(target=_force_kill, daemon=True).start()
        self.sim_process = None
        super(HpsRqtLaunchPlugin, self).shutdown_plugin()
