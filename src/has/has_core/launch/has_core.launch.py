from launch import LaunchDescription
from launch.actions import OpaqueFunction, LogInfo, IncludeLaunchDescription, Shutdown
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution

from launch.launch_description_sources import PythonLaunchDescriptionSource

import os
import yaml

_LAUNCH_CONFIG_CACHE = None


def load_launch_config_func(context, *args, **kwargs):
    """
    OpaqueFunction 用于在 launch 启动时进行单次配置读取。
    如果配置读取失败，返回 Shutdown action 立即停止 launch。
    成功时返回 LogInfo action，表示配置已加载。
    """
    global _LAUNCH_CONFIG_CACHE
    
    launch_yaml = get_launch_yaml_path()
    actions = []

    if not launch_yaml:
        actions.append(LogInfo(msg='[ERROR] HAS_CONFIG_DIR 未设置，无法加载配置，launch 停止'))
        actions.append(Shutdown(reason='HAS_CONFIG_DIR not set'))
        return actions

    if not os.path.exists(launch_yaml):
        actions.append(LogInfo(msg=f'[ERROR] 未找到 {launch_yaml}，launch 停止'))
        actions.append(Shutdown(reason=f'Config file not found: {launch_yaml}'))
        return actions

    try:
        with open(launch_yaml, 'r') as f:
            _LAUNCH_CONFIG_CACHE = yaml.safe_load(f) or {}
        actions.append(LogInfo(msg=f'[INFO] 配置已成功加载: {launch_yaml}'))
    except Exception as e:
        actions.append(LogInfo(msg=f'[ERROR] 读取 {launch_yaml} 失败: {e}，launch 停止'))
        actions.append(Shutdown(reason=f'Failed to load config: {e}'))

    return actions

def get_launch_yaml_path():
    """返回 HAS_CONFIG_DIR 下的 launch.yaml 路径。"""
    config_dir = os.getenv('HAS_CONFIG_DIR')
    if not config_dir:
        print('[WARN] HAS_CONFIG_DIR 未设置，配置读取将使用默认值', flush=True)
        return None
    return os.path.join(config_dir, 'launch.yaml')

def get_launch_config():
    """
    返回已加载的配置 dict。
    注意：此函数假设 load_launch_config_func 已在 launch 启动时执行过。
    """
    global _LAUNCH_CONFIG_CACHE
    if _LAUNCH_CONFIG_CACHE is None:
        _LAUNCH_CONFIG_CACHE = {}
    return _LAUNCH_CONFIG_CACHE

def get_config_value(path, default=None):
    """
    通用配置读取函数，支持顶层 key 和点路径。
    示例：
      - get_config_value('foxglove_bridge', False)
      - get_config_value('track.start_pose.yaw', 0.0)
    """
    config = get_launch_config()
    if not path:
        return default

    # 兼容传入非字符串 key 的场景
    if not isinstance(path, str):
        return config.get(path, default)

    parts = path.split('.')
    current = config

    for part in parts:
        if not isinstance(current, dict) or part not in current:
            return default
        current = current[part]

    return current


def build_config_dependent_actions(context, *args, **kwargs):
    """在配置加载后按需创建动作，确保只读取一次配置缓存。"""
    actions = []

    # sense_cone_bbox_pub_node / sense_cone_bbox_marker_node
    if bool(get_config_value('ros_topics./sense_cone_bbox.enabled', False)):
        topic_name = get_config_value('ros_topics./sense_cone_bbox.topic_name', '/sense_cone_bbox')
        actions.append(
            Node(
                package='has_core',
                executable='sense_cone_bbox_pub_node',
                name='sense_cone_bbox_pub_node',
                parameters=[{
                    'publish_rate': get_config_value('ros_topics./sense_cone_bbox.pub_rate', 20),
                    'topic_name': topic_name,
                    'use_sim_time': bool(get_config_value('use_sim_time', True)),
                }],
                output='screen'
            )
        )
        actions.append(
            Node(
                package='has_core',
                executable='sense_cone_bbox_marker_node',
                name='sense_cone_bbox_marker_node',
                parameters=[{'input_topic': topic_name,
                             'use_sim_time': bool(get_config_value('use_sim_time', True))}],
                output='screen'
            )
        )

    # ins_output_pub_node
    if bool(get_config_value('ros_topics./INSOutput.enabled', False)):
        actions.append(
            Node(
                package='has_core',
                executable='ins_output_pub_node',
                name='ins_output_pub_node',
                parameters=[{
                    'publish_rate': get_config_value('ros_topics./INSOutput.pub_rate', 10),
                    'topic_name': get_config_value('ros_topics./INSOutput.topic_name', '/INSOutput'),
                    'use_sim_time': bool(get_config_value('use_sim_time', True)),
                }],
                output='screen'
            )
        )

    # current_pose_pub_node
    if bool(get_config_value('ros_topics./current_pose.enabled', False)):
        actions.append(
            Node(
                package='has_core',
                executable='current_pose_pub_node',
                name='current_pose_pub_node',
                parameters=[{
                    'publish_rate': get_config_value('ros_topics./current_pose.pub_rate', 10),
                    'topic_name': get_config_value('ros_topics./current_pose.topic_name', '/current_pose'),
                    'use_sim_time': bool(get_config_value('use_sim_time', True)),
                }],
                output='screen'
            )
        )

    # ground_truth_pub_node
    if bool(get_config_value('ros_topics./core/ground_truth.enabled', False)):
        actions.append(
            Node(
                package='has_core',
                executable='ground_truth_pub_node',
                name='ground_truth_pub_node',
                parameters=[{
                    'topic_name': get_config_value('ros_topics./core/ground_truth.topic_name', '/core/ground_truth'),
                    'publish_rate': get_config_value('ros_topics./core/ground_truth.pub_rate', 1),
                    'use_sim_time': bool(get_config_value('use_sim_time', True)),
                }],
                output='screen'
            )
        )

    # lidar_output_pub_node / lidar_output_marker_node
    if bool(get_config_value('ros_topics./lidar_output.enabled', False)):
        topic_name = get_config_value('ros_topics./lidar_output.topic_name', '/lidar_output')
        actions.append(
            Node(
                package='has_core',
                executable='lidar_output_pub_node',
                name='lidar_output_pub_node',
                parameters=[{
                    'publish_rate': get_config_value('ros_topics./lidar_output.pub_rate', 10),
                    'topic_name': topic_name,
                    'use_sim_time': bool(get_config_value('use_sim_time', True)),
                }],
                output='screen'
            )
        )
        actions.append(
            Node(
                package='has_core',
                executable='lidar_output_marker_node',
                name='lidar_output_marker_node',
                parameters=[{'input_topic': topic_name,
                             'use_sim_time': bool(get_config_value('use_sim_time', True))}],
                output='screen'
            )
        )

    # ecu_msg_pub_node
    if bool(get_config_value('ros_topics./ECU_msg.enabled', False)):
        actions.append(
            Node(
                package='has_core',
                executable='ecu_msg_pub_node',
                name='ecu_msg_pub_node',
                parameters=[{
                    'topic_name': get_config_value('ros_topics./ECU_msg.topic_name', '/ECU_msg'),
                    'use_sim_time': bool(get_config_value('use_sim_time', True)),
                }],
                output='screen'
            )
        )

    # launch_foxglove_bridge
    if bool(get_config_value('foxglove_bridge', False)):
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([
                        FindPackageShare('has_core'),
                        'launch/launch_foxglove_bridge.launch.py'
                    ])
                )
            )
        )

        # racecar_mesh_pub_node：向 Foxglove 发布车模 mesh（SceneUpdate，100Hz 节流）
        actions.append(
            Node(
                package='has_core',
                executable='racecar_mesh_pub_node',
                name='racecar_mesh_pub_node',
                parameters=[{'use_sim_time': bool(get_config_value('use_sim_time', True))}],
                output='screen'
            )
        )

        # cone_mesh_pub_node：向 Foxglove 发布赛道锥桶 mesh（SceneUpdate，1Hz 兜底重发）
        actions.append(
            Node(
                package='has_core',
                executable='cone_mesh_pub_node',
                name='cone_mesh_pub_node',
                parameters=[{'use_sim_time': bool(get_config_value('use_sim_time', True))}],
                output='screen'
            )
        )

    # final_waypoints_pub_node
    if bool(get_config_value('ros_topics./final_waypoints.enabled', False)):
        actions.append(
            Node(
                package='has_core',
                executable='final_waypoints_pub_node',
                name='final_waypoints_pub_node',
                parameters=[{
                    'publish_rate': get_config_value('ros_topics./final_waypoints.pub_rate', 10),
                    'topic_name': get_config_value('ros_topics./final_waypoints.topic_name', '/final_waypoints'),
                    'use_sim_time': bool(get_config_value('use_sim_time', True)),
                }],
                output='screen'
            )
        )

    # planning_simulator_node
    if bool(get_config_value('planning_simulator_node', False)):
        actions.append(
            Node(
                package='has_core',
                executable='planning_simulator_node',
                name='planning_simulator_node',
                parameters=[{'use_sim_time': bool(get_config_value('use_sim_time', True))}],
                output='screen'
            )
        )

    # racecar_state_node / command_sub_node（无定时器，use_sim_time 对它们无实际影响，
    # 仅保持一致）
    actions.append(
        Node(
            package='has_core',
            executable='racecar_state_node',
            name='racecar_state_node',
            parameters=[{'use_sim_time': bool(get_config_value('use_sim_time', True))}],
            output='screen'
        )
    )
    actions.append(
        Node(
            package='has_core',
            executable='command_sub_node',
            name='command_sub_node',
            parameters=[{'use_sim_time': bool(get_config_value('use_sim_time', True))}],
            output='screen'
        )
    )

    return actions


def generate_launch_description():
    ld = LaunchDescription()

    # 配置加载栅栏：在 launch 启动时立即执行，成功才继续
    load_config = OpaqueFunction(function=load_launch_config_func)
    ld.add_action(load_config)

    # 配置依赖动作：在配置加载后创建，避免读取时机过早
    config_dependent_actions = OpaqueFunction(function=build_config_dependent_actions)
    ld.add_action(config_dependent_actions)

    # racecar_state_node / command_sub_node 已并入 build_config_dependent_actions
    # （需读取 use_sim_time 配置，须在配置加载后创建）。

    # 运行控制面板已并入 has_rqt_launch（use_gui 模式），此处不再单独启动 has_rqt_control。
    # 需要手动控制面板时：ros2 run rqt --standalone has_rqt_control.has_rqt_control_plugin.HasRqtControlPlugin

    # launch_gazebo
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('has_core'),
                'launch/launch_gazebo.launch.py'
            ])
        )
    )
    ld.add_action(gazebo)

    # launch_bridge
    bridge = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('has_core'),
                'launch/launch_bridge.launch.py'
            ])
        )
    )
    ld.add_action(bridge)

    # load_racecar
    load_racecar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('has_description'),
                'launch/load_racecar.launch.py'
            ])
        )
    )
    ld.add_action(load_racecar)

    return ld
