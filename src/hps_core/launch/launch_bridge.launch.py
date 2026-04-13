from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    ld = LaunchDescription()
    
    # 算法仿真桥接节点
    algo_sim_bridge_node = Node(
        package='hps_core',
        executable='algo_sim_bridge_node',
        name='algo_sim_bridge_node',
        output='screen',
    )
    ld.add_action(algo_sim_bridge_node)

    # TF 发布节点
    tf_pub_node = Node(
        package='hps_core',
        executable='tf_pub_node',
        name='tf_pub_node',
        output='screen',
    )
    ld.add_action(tf_pub_node)

    # ros_gz_bridge 节点
    ros_gz_bridge_config_file = os.path.join(
        get_package_share_directory('hps_core'),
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
            '-p', f'config_file:={ros_gz_bridge_config_file}'
        ]
    )
    ld.add_action(ros_gz_bridge)

    return ld