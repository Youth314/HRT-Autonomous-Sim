import os
import shutil
import signal
import subprocess
import time
from datetime import datetime

from python_qt_binding.QtCore import Qt, QTimer
from python_qt_binding.QtGui import QColor, QPalette, QTextCursor
from python_qt_binding.QtWidgets import QApplication, QWidget
from qt_gui.plugin import Plugin

# 导入pyuic生成的UI类
from has_rqt_launch.ui.has_launch_ui import Ui_HRTAutonomousSimLaunch

from has_rqt_launch.track_viewer import TrackViewer
from has_rqt_launch.config_controller import ConfigControllerMixin
from has_rqt_launch.control_panel import ControlPanelMixin
from has_rqt_launch.log_formatter import LogFormatter
from has_rqt_launch.ui_style import apply_sim_status


def _gz_tool_names():
    """Gazebo 工具命令与消息命名空间按 ROS_DISTRO 选择。

    Humble(Fortress)=ign + ignition.msgs；Jazzy(Harmonic)=gz + gz.msgs——
    Harmonic 不提供 ign 命令，服务端注册 gz.msgs.* 类型。
    """
    if os.environ.get('ROS_DISTRO', '') == 'jazzy':
        return 'gz', 'gz.msgs'
    return 'ign', 'ignition.msgs'


def _classify_service_result(result):
    """根据 ign service 的输出判断请求是否真正送达。

    ign service 的 returncode 不可靠（超时同样返回 0），必须解析输出：
      - stdout 含 "data: true"  → 服务端已确认成功；
      - stdout 含 "data: false" → 服务端明确拒绝；
      - stderr 含 "timed out"   → 请求未送达（服务不存在/响应超时）；
      - 其他 stderr（如 protobuf 解析错误）→ 请求文本非法或未知失败。
    返回 (is_success, detail)。
    """
    out = result.stdout or ''
    err = (result.stderr or '').strip()
    if 'data: true' in out:
        return True, '服务端已确认'
    if 'data: false' in out:
        return False, f'服务端返回拒绝(data: false): {err}'
    if 'timed out' in err or 'timed out' in out:
        return False, f'服务请求超时，未送达: {err}'
    if err:
        return False, err
    return False, '未知失败（未收到 data: true 响应）'


def _request_gz_service(service, reqtype, reptype, request_text,
                        retries=1, retry_interval=1.0, timeout_ms=5000):
    """带重试地调用 gz 服务请求，返回 (is_success, detail)。

    工具命令按 ROS_DISTRO 选择（_gz_tool_names），用 shutil.which 从 PATH 解析
    （与 gz_sim.launch.py 的 get_executable_path 一致，保证客户端与服务端
    同版本同 transport），解析不到再回退固定路径。外层 subprocess 超时 =
    timeout_ms + 3s 余量，避免外层提前掐掉内层请求。
    """
    cmd_name, _ns = _gz_tool_names()
    gz_bin = shutil.which(cmd_name) or f'/usr/bin/{cmd_name}'
    detail = ''
    for attempt in range(retries + 1):
        cmd = [gz_bin, 'service', '-s', service,
               '--reqtype', reqtype,
               '--reptype', reptype,
               '--timeout', str(timeout_ms),
               '-r', request_text]
        try:
            result = subprocess.run(cmd, capture_output=True, text=True,
                                    timeout=timeout_ms / 1000 + 3)
        except Exception as e:
            ok, detail = False, f'调用异常: {e}'
        else:
            ok, detail = _classify_service_result(result)
        if ok:
            return True, detail
        if attempt < retries:
            time.sleep(retry_interval)
    return False, detail


class HasRqtLaunchPlugin(ConfigControllerMixin, ControlPanelMixin, Plugin):
    # 日志面板滚动尾部最大行数（QPlainTextEdit 自动丢弃最旧块，限制内存）。
    _LOG_MAX_BLOCKS = 5000
    # last_run.log 轮转阈值（超过后改名 .1，删更老的）。
    _LOG_MAX_BYTES = 100 * 1024 * 1024
    # 日志管道非阻塞读取轮询间隔。
    _LOG_DRAIN_INTERVAL_MS = 100

    def __init__(self, context):
        """插件初始化函数"""
        super(HasRqtLaunchPlugin, self).__init__(context)
        self.context = context

        self.current_config = {}  # 当前 GUI 配置字典

        self.track_config = {}  # 当前选择赛道的配置字典（从对应的 *.track.json 文件中读取）

        # 仿真 launch 子进程句柄（StartSim 创建，StopSim / 插件关闭时使用）
        self.sim_process = None
        # 是否已发起过一次启动（区分初始"未启动"与运行结束后的"已停止"）
        self._sim_started = False

        # 是否已请求 gz-server 优雅停止（用于状态标签）。
        self._stop_requested = False

        # 第二层保险的进程级强杀阶段：None / 'term' / 'kill'（驱动 stopping_term/kill 状态）。
        self._kill_escalated = None

        # 当前是否处于暂停状态（PauseGazeboPushButton 切换用）。
        self._gazebo_paused = False

        # 日志显示与落盘状态
        self._log_view = None       # 日志面板（LogViewPlainTextEdit）
        self._log_file = None       # last_run.log（始终写，超限轮转）
        self._log_archive_file = None  # 时间戳副本（勾选"保留时间戳副本"时）
        self._log_stdout = None     # 子进程 stdout 管道（独立持有以便读取尾部缓冲）
        self._log_bytes = 0         # 当前 last_run.log 已写字节数
        self._log_eof = True        # 管道是否已读到 EOF
        self._log_formatter = None  # 日志格式化器（ANSI 原色 + 严重级别标签着色）

        # ==================== 配置侧初始化 ====================
        # 初始化 rqt 插件
        self.init_plugin()
        # 初始化日志面板
        self._init_log_view()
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

        # 日志管道轮询：非阻塞读子进程 stdout，追加到面板并写文件
        self._log_timer = QTimer(self._widget)
        self._log_timer.timeout.connect(self._drain_log)
        self._log_timer.start(self._LOG_DRAIN_INTERVAL_MS)

        # 连接信号和槽（放在最后，避免初始化加载阶段触发回调）
        self.connect_signals()

    def connect_signals(self):
        """连接信号和槽的函数"""
        self.connect_config_signals()
        self.connect_control_signals()
        # 启动/停止/暂停仿真按钮
        self._ui.StartSimButton.clicked.connect(self.on_StartSimulation_clicked)
        self._ui.StopSimButton.clicked.connect(self.on_StopSimulation_clicked)
        self._ui.PauseGazeboPushButton.clicked.connect(self.on_PauseGazebo_clicked)

    # ========================= 初始化 =========================

    # rqt 插件初始化
    def init_plugin(self):
        """插件初始化"""
        # 设置对象名称
        self.setObjectName('HasRqtLaunchPlugin')
        # 创建QWidget实例并设置到widget上
        self._widget = QWidget()
        # 创建UI实例并设置到widget上
        self._ui = Ui_HRTAutonomousSimLaunch()
        self._ui.setupUi(self._widget)
        # 加载主题样式（qdarkstyle dark，运行时经 pip 包加载）
        self._load_style_sheet()
        # 赛道缩略图渲染器
        self.track_viewer = TrackViewer(self._ui.TrackGraphicsView)
        # 将widget添加到用户界面
        self.context.add_widget(self._widget)
        # 覆盖 rqt 默认窗口标题（默认是 "<包名>__<插件名> - rqt"）
        self._widget.window().setWindowTitle('HAS Launcher')

    # 主题变体：Breeze 提供 dark / light / dark-blue / dark-cyan / light-blue 等，
    # 默认 dark-blue，可用 HAS_THEME 环境变量覆盖（如 HAS_THEME=light has run）。
    DEFAULT_THEME = 'dark-blue'

    def _load_style_sheet(self):
        """加载 BreezeStyleSheets 主题并应用到整个 QApplication。

        主题资源已 vendor 在 has_rqt_launch/vendor/（见该目录 LICENSE），
        编译资源模块在 import 时注册 :/ 前缀，再按主题名读 :/<theme>/stylesheet.qss。

        主题应用在 app 级而非插件 widget：
          - Breeze 的 QSS 含全局 QWidget 背景规则，widget 级应用时 rqt
            主窗口/dock 的裸背景仍是默认浅色，顶部/底部会出现白条；
          - 同时按主题明暗设置 app 的 QPalette，并让插件根 widget 绘制 QSS
            背景，保证未覆盖区域（主窗口背景、根 widget 自身）也是同色。
        """
        try:
            # 注册编译资源（:/breeze 前缀下包含各主题 stylesheet.qss 与图标）
            import has_rqt_launch.vendor.breeze_pyqt5  # noqa: F401
            from python_qt_binding.QtCore import QFile, QIODevice, QTextStream

            theme = os.getenv('HAS_THEME', self.DEFAULT_THEME)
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

        self.save_config_to_yaml(self.has_core_config_path)
        self._setup_log_targets()

        try:
            # 以新会话（进程组）方式启动 ros2 launch：PID 即 PGID，
            # 停止链路为 服务请求(重试) → killpg 信号升级 → pkill 兜底。
            # stdout 走管道由 _drain_log 定时读取（界面滚动尾 + 文件落盘），HAS_LOG_DIR 等
            # 环境变量随 rqt 进程继承。
            self.sim_process = subprocess.Popen(
                ['ros2', 'launch', 'has_core', 'has_core.launch.py'],
                start_new_session=True,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
            )
            os.set_blocking(self.sim_process.stdout.fileno(), False)
        except Exception as e:
            print(f'[ERROR] 仿真系统启动失败: {e}', flush=True)
            self.sim_process = None
            self._close_log_files()
        else:
            # 新一次启动：接管 stdout 管道，复位停止/暂停状态与日志格式化器
            self._log_stdout = self.sim_process.stdout
            self._log_eof = False
            self._stop_requested = False
            self._kill_escalated = None
            self._gazebo_paused = False
            self._sim_started = True
            if self._log_formatter is not None:
                self._log_formatter.reset()
            if self._log_view is not None:
                self._log_view.clear()
        self._update_sim_controls()

    def on_StopSimulation_clicked(self):
        """处理停止仿真按钮点击事件的回调函数。

        停止链路分两层：
          第一次点击：先通过 gz 的 /server_control 服务优雅停止（带重试），
                      重试耗尽后自动升级到进程级强杀兜底；
          第二次点击（_stop_requested 已置位）：直接执行进程级强杀。
        gz-server 退出 → 其父进程 sh 退出 → launch 的 on_exit_shutdown 触发
        → launch 关闭所有节点。强杀兜底限定在本 sim 进程组，不误伤其他进程。
        """
        proc = self.sim_process
        if proc is None or proc.poll() is not None:
            self.sim_process = None
            self._stop_requested = False
            self._kill_escalated = None
            print('[INFO] 仿真未在运行。', flush=True)
            self._update_sim_controls()
            return

        if self._stop_requested:
            # 第二次点击：直接第二层保险（进程级强杀）。
            self._force_kill_sim()
        else:
            self._stop_requested = True
            self._request_server_stop(
                retries=1, retry_interval=1.0, timeout_ms=5000, escalate=True)
        self._update_sim_controls()

    def _request_server_stop(self, retries=1, retry_interval=1.0,
                             timeout_ms=5000, escalate=False, wait_exit_s=10.0):
        """带重试地请求 gz-server 优雅停止；成功后等待 launch 树收敛退出。

        该服务按 gz transport 分区路由，只作用于本机本分区的 gz-server，
        是官方设计的无头模式停止入口，不误杀其他进程。
        gz service 的 returncode 在超时与成功时都是 0，因此按响应文本
        （data: true / timed out）严格判定是否送达，避免"已请求"假成功。

        收敛等待：请求成功只代表 gz-server 已退出，整树关闭还依赖
        gz_sim.launch.py 的 on_exit_shutdown 间接链；轮询 sim_process
        退出确认全树收敛，超时说明链未生效（会残留旧节点继续驱动车辆），
        按 escalate 升级进程级强杀补齐。
        """
        _cmd, msgs_ns = _gz_tool_names()
        ok, detail = _request_gz_service(
            '/server_control',
            f'{msgs_ns}.ServerControl',
            f'{msgs_ns}.Boolean',
            'stop: 1',
            retries=retries,
            retry_interval=retry_interval,
            timeout_ms=timeout_ms,
        )
        if ok:
            proc = self.sim_process
            if proc is not None:
                deadline = time.time() + wait_exit_s
                while time.time() < deadline and proc.poll() is None:
                    time.sleep(0.2)
                if proc.poll() is None:
                    print(
                        f'[WARN] gz-server 已停止但 launch 树 {wait_exit_s:.0f}s 内未收敛，'
                        '升级进程级强杀兜底。', flush=True)
                    if escalate:
                        self._force_kill_sim()
                    return False
            print('[INFO] gz-server 停止请求已送达，launch 树已收敛退出。', flush=True)
            return True
        print(f'[WARN] 调用 /server_control 失败: {detail}。', flush=True)
        if escalate:
            self._force_kill_sim()
        return False

    def _force_kill_sim(self):
        """第二层保险：进程级强杀（仅当仿真仍在运行）。

        安全边界：
          - sim_process 以 start_new_session=True 启动，其 PID 即本 sim 会话的
            PGID，os.killpg 只作用于该进程组，绝不波及组外进程；
          - 升级顺序 SIGTERM → 等待 2s → SIGKILL，全程记录 _kill_escalated
            状态（复用 ui_style 的 stopping_term / stopping_kill）；
          - 组内杀不干净（gz-server 脱离进程组）时才按 'ign gazebo' pkill -9
            兜底，仅限单 sim 环境，并打印日志便于排查。
        """
        proc = self.sim_process
        if proc is None or proc.poll() is not None:
            print('[WARN] 仿真未在运行，无需强杀。', flush=True)
            return
        pgid = proc.pid
        for signame, sig in (('SIGTERM', signal.SIGTERM), ('SIGKILL', signal.SIGKILL)):
            try:
                os.killpg(pgid, sig)
            except ProcessLookupError:
                # 进程组已不存在，停止升级。
                break
            except OSError as e:
                print(f'[WARN] 向仿真进程组发送 {signame} 失败: {e}。', flush=True)
                break
            self._kill_escalated = 'term' if sig == signal.SIGTERM else 'kill'
            print(f'[WARN] 已向仿真进程组发送 {signame} (PGID={pgid})。', flush=True)
            time.sleep(2)
            if proc.poll() is not None:
                break
        if proc.poll() is None:
            # gz-server 脱离进程组的最后兜底（argv 含 'ign gazebo'/'gz sim'，
            # headless 下就是服务器本体；进程名按版本选择）。
            gz_proc = 'gz sim' if os.environ.get('ROS_DISTRO', '') == 'jazzy' else 'ign gazebo'
            try:
                result = subprocess.run(
                    ['pkill', '-9', '-f', gz_proc],
                    capture_output=True, text=True, timeout=5,
                )
                print(f'[WARN] 已对 gz-server 执行 pkill -9 (rc={result.returncode})。', flush=True)
            except Exception as e:
                print(f'[WARN] pkill gz-server 失败: {e}，请手动 pkill -9 -f "ign gazebo"。', flush=True)

    def on_PauseGazebo_clicked(self):
        """处理暂停/继续 Gazebo 按钮点击事件：翻转暂停状态并调用 gz 服务。"""
        proc = self.sim_process
        if proc is None or proc.poll() is not None:
            self._gazebo_paused = False
            print('[WARN] 仿真未在运行，无法暂停/继续。', flush=True)
            self._update_sim_controls()
            return

        self._gazebo_paused = not self._gazebo_paused
        self._request_pause_gazebo(self._gazebo_paused)
        self._update_sim_controls()

    def _request_pause_gazebo(self, pause):
        """调用 gz 的 /world/default_world/control 服务暂停/恢复仿真。

        请求类型按版本选择（ignition.msgs/gz.msgs.WorldControl），
        其 pause 字段为 true 暂停、false 恢复。
        与 _request_server_stop 相同，按响应文本严格判定送达与否；暂停失败无害，
        不做重试升级。
        """
        _cmd, msgs_ns = _gz_tool_names()
        ok, detail = _request_gz_service(
            '/world/default_world/control',
            f'{msgs_ns}.WorldControl',
            f'{msgs_ns}.Boolean',
            'pause: 1' if pause else 'pause: 0',
            retries=0,
            timeout_ms=5000,
        )
        if ok:
            print(f'[INFO] 已请求 gz {"暂停" if pause else "继续"} (data: true)。', flush=True)
        else:
            print(f'[WARN] 调用 /world/default_world/control 失败: {detail}。', flush=True)

    # ======================== 仿真状态管理 ========================

    def _update_sim_controls(self):
        """根据仿真进程存活状态同步 Start/Stop/暂停按钮、按钮文本与状态标签。"""
        proc = self.sim_process
        running = proc is not None and proc.poll() is None
        if proc is not None and proc.poll() is not None:
            # 进程已退出，回收句柄并复位停止/强杀/暂停状态
            self.sim_process = None
            self._stop_requested = False
            self._kill_escalated = None
            self._gazebo_paused = False

        self._ui.StartSimButton.setEnabled(not running)
        self._ui.StopSimButton.setEnabled(running)
        self._ui.PauseGazeboPushButton.setEnabled(running)
        self._ui.PauseGazeboPushButton.setText(
            '继续 Gazebo' if self._gazebo_paused else '暂停 Gazebo')

        if not running:
            status_key = 'stopped' if self._sim_started else 'idle'
        elif self._kill_escalated == 'kill':
            status_key = 'stopping_kill'
        elif self._kill_escalated == 'term':
            status_key = 'stopping_term'
        elif self._stop_requested:
            status_key = 'stopping'
        else:
            status_key = 'running'
        apply_sim_status(self._ui.LaunchGroupBox, status_key)

    # ======================== 日志显示与落盘 ========================

    def _init_log_view(self):
        """初始化日志面板：滚动尾部上限 + 格式化器（readOnly 已在 .ui 中设置）。"""
        self._log_view = self._ui.LogViewPlainTextEdit
        self._log_view.setMaximumBlockCount(self._LOG_MAX_BLOCKS)
        theme = os.getenv('HAS_THEME', self.DEFAULT_THEME)
        self._log_formatter = LogFormatter(dark=theme.startswith('dark'))

    def _setup_log_targets(self):
        """为本次运行打开日志文件：始终写轮转 last_run.log；勾选则另存时间戳副本。"""
        self._close_log_files()
        self._log_bytes = 0

        log_dir = os.path.join(os.getenv('HAS_LOG_DIR', ''), 'terminal_logs')
        try:
            os.makedirs(log_dir, exist_ok=True)
        except OSError as e:
            print(f'[WARN] 创建日志目录失败（{e}），本次仅显示到界面。', flush=True)
            return

        last_run_path = os.path.join(log_dir, 'last_run.log')
        try:
            self._log_file = open(last_run_path, 'wb')
            print(f'[INFO] 仿真日志写入: {last_run_path}', flush=True)
        except OSError as e:
            print(f'[WARN] 打开 {last_run_path} 失败（{e}），本次仅显示到界面。', flush=True)

        if self._ui.TerminalLogOutputCheckBox.isChecked():
            timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
            archive_path = os.path.join(log_dir, f'terminal_{timestamp}.log')
            try:
                self._log_archive_file = open(archive_path, 'wb')
                print(f'[INFO] 仿真日志另存副本: {archive_path}', flush=True)
            except OSError as e:
                print(f'[WARN] 打开 {archive_path} 失败（{e}）。', flush=True)

    def _drain_log(self):
        """非阻塞读取子进程 stdout，追加到面板并写文件；读到 EOF 后收尾。"""
        stream = self._log_stdout
        if stream is None or self._log_eof:
            return

        try:
            while True:
                try:
                    chunk = os.read(stream.fileno(), 8192)
                except BlockingIOError:
                    break
                if not chunk:
                    # EOF：管道排空，收尾
                    self._log_eof = True
                    self._log_stdout = None
                    self._close_log_files()
                    break
                self._append_log_text(chunk.decode('utf-8', errors='replace'))
        except (ValueError, OSError):
            # 管道句柄已失效（进程异常退出/清理），安全收尾
            self._log_eof = True
            self._log_stdout = None
            self._close_log_files()

    def _append_log_text(self, text):
        """把文本交给格式化器（解析 ANSI 原色 + 严重级别标签），追加到面板并写文件。"""
        segments = self._log_formatter.feed(text)
        if not segments:
            return
        clean = ''.join(t for t, _ in segments)
        if self._log_view is not None:
            self._append_log_view(segments)
        if clean:
            self._write_log_files(clean.encode('utf-8', errors='replace'))

    def _append_log_view(self, segments):
        """把 (text, format) 段追加到日志面板；仅在用户处于底部时跟随滚动。"""
        view = self._log_view
        scrollbar = view.verticalScrollBar()
        at_bottom = scrollbar.value() >= scrollbar.maximum() - 4

        cursor = view.textCursor()
        cursor.movePosition(QTextCursor.End)
        for text, fmt in segments:
            cursor.setCharFormat(fmt)
            cursor.insertText(text)

        if at_bottom:
            view.verticalScrollBar().setValue(view.verticalScrollBar().maximum())

    def _write_log_files(self, chunk):
        """把日志块写入当前文件（含轮转）。"""
        if self._log_file is not None:
            try:
                self._log_file.write(chunk)
                self._log_file.flush()
                self._log_bytes += len(chunk)
            except OSError as e:
                print(f'[WARN] 写入 last_run.log 失败: {e}', flush=True)
                self._log_file = None
            else:
                if self._log_bytes >= self._LOG_MAX_BYTES:
                    self._rotate_log()
        if self._log_archive_file is not None:
            try:
                self._log_archive_file.write(chunk)
                self._log_archive_file.flush()
            except OSError as e:
                print(f'[WARN] 写入时间戳副本失败: {e}', flush=True)
                self._log_archive_file = None

    def _rotate_log(self):
        """last_run.log 超限轮转：改名 .1（删更老），重新打开。"""
        path = self._log_file.name
        try:
            self._log_file.close()
        except OSError:
            pass
        self._log_file = None

        backup = path + '.1'
        try:
            if os.path.exists(backup):
                os.remove(backup)
            os.replace(path, backup)
        except OSError as e:
            print(f'[WARN] 日志轮转失败: {e}', flush=True)
        try:
            self._log_file = open(path, 'wb')
            self._log_bytes = 0
        except OSError as e:
            print(f'[ERROR] 轮转后重新打开日志失败: {e}', flush=True)
            self._log_file = None

    def _close_log_files(self):
        """关闭本次运行的日志文件。"""
        for f in (self._log_file, self._log_archive_file):
            if f is not None:
                try:
                    f.close()
                except OSError:
                    pass
        self._log_file = None
        self._log_archive_file = None

    def shutdown_plugin(self):
        """插件关闭时清理：若仿真仍在运行则请求 gz-server 优雅停止。

        先打印日志再调用 _request_server_stop：若进程在请求完成前被强制结束，
        日志只会有本条，不会有 _request_server_stop 的结果，据此可定位问题。
        失败或收敛超时 escalate=True 触发进程级强杀兜底，避免插件退出后
        残留 gz-server / 节点。wait_exit_s=3 限制关窗等待时长：
        收敛确认在 Windows 关闭宽限内尽力而为，超时直接强杀，不拖住退出。
        """
        proc = self.sim_process
        if proc is not None and proc.poll() is None:
            print('[INFO] 插件关闭，正在请求 gz-server 优雅停止...', flush=True)
            try:
                self._request_server_stop(
                    retries=0, retry_interval=0.5, timeout_ms=3000,
                    escalate=True, wait_exit_s=3.0)
            except Exception:
                pass
        self.sim_process = None
        self._log_stdout = None
        self._log_eof = True
        self._close_log_files()
        super(HasRqtLaunchPlugin, self).shutdown_plugin()
