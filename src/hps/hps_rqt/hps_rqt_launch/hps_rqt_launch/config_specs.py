from dataclasses import dataclass
from typing import Any, Callable, Tuple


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
