from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    random_teleport_node = Node(
        package='hps_testing',
        executable='random_teleport_node',
        name='random_teleport_node',
        output='screen',
    )

    return LaunchDescription([
        random_teleport_node,
    ])
