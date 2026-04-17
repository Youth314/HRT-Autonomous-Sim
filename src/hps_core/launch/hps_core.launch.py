from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.actions import IncludeLaunchDescription, ExecuteProcess
from launch.substitutions import PathJoinSubstitution

from launch.launch_description_sources import PythonLaunchDescriptionSource

import os
import yaml

_LAUNCH_CONFIG_CACHE = None


def get_launch_yaml_path():
    """返回 HPS_CONFIG_DIR 下的 launch.yaml 路径。"""
    config_dir = os.getenv('HPS_CONFIG_DIR')
    if not config_dir:
        print('[WARN] HPS_CONFIG_DIR 未设置，配置读取将使用默认值', flush=True)
        return None
    return os.path.join(config_dir, 'launch.yaml')


def get_launch_config():
    """读取并缓存 launch.yaml，返回 dict。"""
    global _LAUNCH_CONFIG_CACHE
    if _LAUNCH_CONFIG_CACHE is not None:
        return _LAUNCH_CONFIG_CACHE

    launch_yaml = get_launch_yaml_path()
    if not launch_yaml or not os.path.exists(launch_yaml):
        if launch_yaml:
            print(f'[WARN] 未找到 {launch_yaml}，配置读取将使用默认值', flush=True)
        _LAUNCH_CONFIG_CACHE = {}
        return _LAUNCH_CONFIG_CACHE

    try:
        with open(launch_yaml, 'r') as f:
            _LAUNCH_CONFIG_CACHE = yaml.safe_load(f) or {}
    except Exception as e:
        print(f'[WARN] 读取 {launch_yaml} 出错: {e}，配置读取将使用默认值', flush=True)
        _LAUNCH_CONFIG_CACHE = {}

    return _LAUNCH_CONFIG_CACHE


def get_config_value(key, default=None):
    """按顶层 key 获取配置值，不存在时返回 default。"""
    return get_launch_config().get(key, default)


def load_default_foxglove_bridge():
    """从 HPS_CONFIG_DIR/launch.yaml 读取 foxglove_bridge 默认值。"""
    return bool(get_config_value('foxglove_bridge', False))

def generate_launch_description():
    ld = LaunchDescription()

    # racecar_state_node
    racecar_state_node = Node(
        package='hps_core',
        executable='racecar_state_node',
        name='racecar_state_node',
        output='screen'
    )
    ld.add_action(racecar_state_node)

    # sense_cone_bbox_pub_node
    sense_cone_bbox_pub_node = Node(
        package='hps_core',
        executable='sense_cone_bbox_pub_node',
        name='sense_cone_bbox_pub_node',
        output='screen'
    )
    ld.add_action(sense_cone_bbox_pub_node)

    # sense_cone_bbox_marker_node
    sense_cone_bbox_marker_node = Node(
        package='hps_core',
        executable='sense_cone_bbox_marker_node',
        name='sense_cone_bbox_marker_node',
        output='screen'
    )
    ld.add_action(sense_cone_bbox_marker_node)

    # ins_output_pub_node
    ins_output_pub_node = Node(
        package='hps_core',
        executable='ins_output_pub_node',
        name='ins_output_pub_node',
        output='screen'
    )
    ld.add_action(ins_output_pub_node)

    # 启动控制 GUI
    control_gui = ExecuteProcess(
        cmd=['rqt', '--standalone', 'hps_rqt_control.hps_rqt_control_plugin.HpsRqtControlPlugin'],
        output='screen',
    )
    ld.add_action(control_gui)

    # launch_gazebo
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('hps_core'),
                'launch/launch_gazebo.launch.py'
            ])
        )
    )
    ld.add_action(gazebo)

    # launch_bridge
    bridge = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('hps_core'),
                'launch/launch_bridge.launch.py'
            ])
        )
    )
    ld.add_action(bridge)

    # launch_foxglove_bridge
    if load_default_foxglove_bridge():
        foxglove_bridge = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('hps_core'),
                    'launch/launch_foxglove_bridge.launch.py'
                ])
            )
        )
        ld.add_action(foxglove_bridge)

    # current_pose_pub_node
    current_pose_pub_node = Node(
        package='hps_core',
        executable='current_pose_pub_node',
        name='current_pose_pub_node',
        output='screen'
    )
    ld.add_action(current_pose_pub_node)

    # load_track
    load_track = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('hps_description'),
                'launch/load_track.launch.py'
            ])
        )
    )
    ld.add_action(load_track)

    # load_racecar
    load_racecar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('hps_description'),
                'launch/load_racecar.launch.py'
            ])
        )
    )
    ld.add_action(load_racecar)

    return ld
