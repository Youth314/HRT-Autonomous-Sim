from dataclasses import dataclass
from typing import Any, Callable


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
    config_file: str = ''                           # 对应节点系统配置文件（hps_core/config/<file>），配置按钮打开
    config_button: str = ''                         # 打开该文件的按钮控件名；为空则不接线


@dataclass(frozen=True)
class TopicSpec:
    """ros_topics 配置项：列表行（启用 + 话题名 + 频率 + 配置按钮）或仅开关（独立复选框）。

    共通的每话题配置只有：是否启用、话题名、发布频率（统一定时器发布，无发布模式）。
    其余深度配置留在各节点自己的 yaml 中，由列表行的「配置」按钮打开。
    """
    topic: str                               # ROS 话题名（launch.yaml ros_topics 下的键，亦为默认话题名）
    prefix: str = ''                         # 仅独立复选框(list_row=False)的控件名前缀；列表行留空
    default_rate: int = 10
    config_file: str = ''                    # 对应节点系统配置文件（hps_core/config/<file>），配置按钮打开
    has_rate: bool = True
    list_row: bool = True                    # True 进 TopicGroupBox 列表；False 为独立复选框


# 顶层配置项
WIDGET_SPECS = [
    WidgetSpec('gazebo_log', 'GazeboLogCheckBox', 'bool', False),
    WidgetSpec('gazebo_auto_run', 'GazeboAutoRunCheckBox', 'bool', False),
    WidgetSpec('gazebo_headless', 'GazeboHeadlessModeCheckBox', 'bool', False),
    WidgetSpec('terminal_log_output', 'TerminalLogOutputCheckBox', 'bool', False),
    WidgetSpec('control_snapshot', 'ControlSnapshotCheckBox', 'bool', False),
    WidgetSpec('foxglove_bridge', 'FoxgloveBridgeCheckBox', 'bool', False),
    WidgetSpec('use_sim_time', 'UseSimTimeCheckBox', 'bool', True),
    WidgetSpec('planning_simulator_node', 'PlanningSimulatorNodeCheckBox', 'bool', False,
               config_file='planning_simulator.yaml',
               config_button='PlanningSimulatorConfigPushButton'),
    # 执行器命令延迟：launch.yaml 存秒，UI 以毫秒显示
    WidgetSpec('command_delay', 'ControllerDelaySpinBox', 'value', 0.0,
               to_config=lambda ms: ms / 1000.0,
               from_config=lambda s: int(round(float(s) * 1000.0))),
]

# ros_topics 配置项：前 5 个进列表（话题名 + 频率 + 配置按钮）；后 2 个为独立开关
TOPIC_SPECS = [
    TopicSpec('/sense_cone_bbox', default_rate=20, config_file='sense_cone_bbox_pub.yaml'),
    TopicSpec('/INSOutput', default_rate=100, config_file='ins_output_pub.yaml'),
    TopicSpec('/current_pose', default_rate=10, config_file='current_pose_pub.yaml'),
    TopicSpec('/lidar_output', default_rate=10, config_file='lidar_output_pub.yaml'),
    TopicSpec('/final_waypoints', default_rate=10, config_file='final_waypoints_pub.yaml'),
    TopicSpec('/ECU_msg', prefix='AutoResGo', has_rate=False, list_row=False),
    TopicSpec('/core/ground_truth', prefix='GroundTruthPub', has_rate=False, list_row=False),
]


def _topic_settings_name(topic):
    """QSettings 键使用的话题名（与迁移逻辑一致）：/sense_cone_bbox -> sense_cone_bbox"""
    return topic.strip('/').replace('/', '_')
