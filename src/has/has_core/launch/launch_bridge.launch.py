from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from ament_index_python.packages import get_package_share_directory
import os
import yaml


def load_use_sim_time(default=True):
    """从 HPS_CONFIG_DIR/launch.yaml 读取 use_sim_time，缺省用 default。

    本 launch 作为子 launch 被包含，访问不到 has_core.launch.py 的配置缓存，
    故直接读 launch.yaml（与 launch_gazebo.launch.py 的既有模式一致）。
    """
    config_dir = os.getenv('HPS_CONFIG_DIR')
    if not config_dir:
        return default
    launch_yaml = os.path.join(config_dir, 'launch.yaml')
    if not os.path.exists(launch_yaml):
        return default
    try:
        with open(launch_yaml, 'r') as f:
            cfg = yaml.safe_load(f) or {}
        return bool(cfg.get('use_sim_time', default))
    except Exception:
        return default


def generate_launch_description():
    ld = LaunchDescription()
    use_sim_time = load_use_sim_time()

    # TF 发布节点
    tf_pub_node = Node(
        package='has_core',
        executable='tf_pub_node',
        name='tf_pub_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )
    ld.add_action(tf_pub_node)

    # ros_gz_bridge 节点
    ros_gz_bridge_config_file = os.path.join(
        get_package_share_directory('has_core'),
        'config',
        'ros_gz_bridge.yaml'
    )
    ros_gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_parameter_bridge',
        output='screen',
        arguments=[
            '--ros-args',
            '-p', f'config_file:={ros_gz_bridge_config_file}',
            '--log-level', 'WARN',
        ]
    )
    ld.add_action(ros_gz_bridge)

    return ld
