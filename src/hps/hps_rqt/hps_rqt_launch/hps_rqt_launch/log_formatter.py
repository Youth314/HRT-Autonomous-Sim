"""日志管道格式化：把子进程输出转成带格式的文本段。

统一处理两类着色，且转义码不写入文档（保持复制为纯文本）：

- **ANSI SGR 转义**（gazebo 等自带的颜色）：解析 \\x1b[...m，把颜色应用到后续文本段；
  转义序列本身被消费，不进入文档。跨 chunk 的未闭合序列自动暂存衔接。
- **严重级别标签**（行内任意位置匹配）：`[INFO]/[WARN]/[ERROR]/[DEBUG]/[FATAL]`
  （ROS 2）与 `[Msg]/[Wrn]/[Err]/[Dbg]`（Gazebo）给标签上色，ERROR/FATAL 加粗。

当一行已有 ANSI 前景色时（gazebo 自带配色），信任原始配色、不做严重级别覆盖；
无 ANSI 的行才按严重级别标签着色（ROS / launch 输出）。
"""

import re

from python_qt_binding.QtGui import QColor, QFont, QTextCharFormat

# 严重级别标签（行内任意位置，大小写不敏感）
_SEVERITY_RE = re.compile(r'\[(fatal|error|err|warn|wrn|info|msg|debug|dbg)\]', re.IGNORECASE)
_SEVERITY_MAP = {
    '[fatal]': 'fatal',
    '[error]': 'error',
    '[err]': 'error',
    '[warn]': 'warn',
    '[wrn]': 'warn',
    '[info]': 'info',
    '[msg]': 'info',
    '[debug]': 'debug',
    '[dbg]': 'debug',
}

# 严重级别配色（全部硬编码，不依赖 Qt palette）
_DARK = {
    'fatal': QColor('#b0282e'),
    'error': QColor('#da4453'),
    'warn': QColor('#f67400'),
    'info': QColor('#8fb9d9'),
    'debug': QColor('#7f8c8d'),
}
_LIGHT = {
    'fatal': QColor('#a52828'),
    'error': QColor('#c0392b'),
    'warn': QColor('#9d6500'),
    'info': QColor('#2f6f9f'),
    'debug': QColor('#7f8c8d'),
}

# ANSI 基础前景色（近似终端配色，dark/light 通用）
_ANSI_COLORS = {
    30: '#1e1e1e', 31: '#da4453', 32: '#2ecc71', 33: '#f6b93b',
    34: '#3daee9', 35: '#c0392b', 36: '#27ae60', 37: '#eff0f1',
    90: '#7f8c8d', 91: '#e74c3c', 92: '#55efc4', 93: '#f9f35b',
    94: '#74b9ff', 95: '#fd79a8', 96: '#00cec9', 97: '#ffffff',
}

# 所有 CSI 序列（含 SGR m）；SGR 单独识别
_ANSI_SEQ_RE = re.compile(r'\x1b\[[0-9;?]*[a-zA-Z]')
_SGR_RE = re.compile(r'\x1b\[([0-9;]*)m')


class LogFormatter:
    """跨 chunk 维护 ANSI SGR 状态，把文本切分为 (text, QTextCharFormat) 段。"""

    def __init__(self, dark=True):
        palette = _DARK if dark else _LIGHT
        self._severity_formats = {}
        for sev in ('fatal', 'error', 'warn', 'info', 'debug'):
            fmt = QTextCharFormat()
            fmt.setForeground(palette[sev])
            if sev in ('fatal', 'error'):
                fmt.setFontWeight(QFont.Bold)
            self._severity_formats[sev] = fmt

        self._pending = ''            # 跨 chunk 未闭合的转义序列
        self._sgr = {'fg': None, 'bold': False}  # 当前 ANSI 状态
        self._fmt_cache = {}          # (fg, bold) -> QTextCharFormat

    def reset(self):
        """新一轮运行前清空状态。"""
        self._pending = ''
        self._sgr = {'fg': None, 'bold': False}
        self._fmt_cache = {}

    def feed(self, text):
        """喂入一段解码后的文本，返回 [(text, QTextCharFormat), ...]。"""
        combined = self._pending + text
        self._pending = ''

        # 尾部未闭合转义序列暂存，等下一块补全
        idx = combined.rfind('\x1b')
        if idx >= 0 and not _ANSI_SEQ_RE.match(combined[idx:]):
            self._pending = combined[idx:]
            combined = combined[:idx]

        segments = []
        pos = 0
        for m in _ANSI_SEQ_RE.finditer(combined):
            if m.start() > pos:
                self._emit_text(segments, combined[pos:m.start()])
            sgr = _SGR_RE.match(m.group(0))
            if sgr:
                self._apply_sgr(sgr.group(1))
            pos = m.end()
        if pos < len(combined):
            self._emit_text(segments, combined[pos:])
        return segments

    def _emit_text(self, segments, run):
        """把一段纯文本切分为带格式段：ANSI 前景生效时信任原色，否则按严重级别标签着色。"""
        if self._sgr['fg'] is not None:
            segments.append((run, self._current_fmt()))
            return

        pos = 0
        for m in _SEVERITY_RE.finditer(run):
            if m.start() > pos:
                segments.append((run[pos:m.start()], self._current_fmt()))
            severity = _SEVERITY_MAP[m.group().lower()]
            segments.append((run[m.start():m.end()], self._severity_formats[severity]))
            pos = m.end()
        if pos < len(run):
            segments.append((run[pos:], self._current_fmt()))

    def _apply_sgr(self, params):
        codes = [int(c) for c in params.split(';') if c]
        if not codes:
            codes = [0]
        i = 0
        while i < len(codes):
            c = codes[i]
            if c == 0:
                self._sgr = {'fg': None, 'bold': False}
            elif c == 1:
                self._sgr['bold'] = True
            elif c == 22:
                self._sgr['bold'] = False
            elif 30 <= c <= 37 or 90 <= c <= 97:
                self._sgr['fg'] = c
            elif c == 39:
                self._sgr['fg'] = None
            elif c == 38:
                # 38;5;n / 38;2;r;g;b：简化处理，置为默认前景
                if i + 1 < len(codes) and codes[i + 1] == 5:
                    i += 2
                elif i + 1 < len(codes) and codes[i + 1] == 2:
                    i += 4
                self._sgr['fg'] = None
            i += 1

    def _current_fmt(self):
        key = (self._sgr['fg'], self._sgr['bold'])
        fmt = self._fmt_cache.get(key)
        if fmt is None:
            fmt = QTextCharFormat()
            fg = self._sgr['fg']
            if fg is not None and fg in _ANSI_COLORS:
                fmt.setForeground(QColor(_ANSI_COLORS[fg]))
            if self._sgr['bold']:
                fmt.setFontWeight(QFont.Bold)
            self._fmt_cache[key] = fmt
        return fmt
