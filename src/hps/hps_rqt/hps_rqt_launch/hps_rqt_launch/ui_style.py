"""UI 表现层：集中管理控件状态 →（显示文本, QSS state 属性）的映射与帮助函数。

颜色定义统一放在 hps_launch.ui 顶层 stylesheet 的 [state=...] 规则里；
本模块只负责"状态 → 文本 + state 属性"的转换，后端逻辑不出现任何样式字面量。
"""

# 仿真状态映射：status_key -> (显示文本, QSS state 属性)
SIM_STATUS = {
    'idle':          ('● 仿真未启动', 'idle'),
    'running':       ('● 仿真运行中', 'running'),
    'stopping':      ('● 正在停止… 再次点击可强制结束', 'stopping'),
    'stopping_term': ('● 已发送 SIGTERM，仍在运行…', 'stopping_term'),
    'stopping_kill': ('● 已发送 SIGKILL，仍在运行…', 'stopping_term'),
    'stopped':       ('● 仿真已停止', 'stopped'),
}


def apply_sim_status(label, status_key):
    """将仿真状态写入状态标签：设置文本 + QSS state 属性，并触发重新绘制。"""
    text, state = SIM_STATUS.get(status_key, SIM_STATUS['idle'])
    label.setText(text)
    label.setProperty('state', state)
    label.style().unpolish(label)
    label.style().polish(label)
