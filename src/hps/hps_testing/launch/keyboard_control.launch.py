from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    keyboard_node = Node(
        package='hps_testing',
        executable='keyboard_control_node',
        name='keyboard_control_node',
        output='screen',
    )

    return LaunchDescription([
        keyboard_node,
    ])
