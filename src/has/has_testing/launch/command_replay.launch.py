from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    trace_file_arg = DeclareLaunchArgument(
        'trace_file',
        default_value='',
        description='Absolute path to the command trace CSV file. If set, it overrides trace_name.',
    )
    trace_name_arg = DeclareLaunchArgument(
        'trace_name',
        default_value='straight_accel',
        description='Trace file name under has_testing/command_traces, with or without .csv suffix.',
    )
    start_delay_arg = DeclareLaunchArgument(
        'start_delay_sec',
        default_value='2.0',
        description='Delay before replay starts.',
    )
    loop_arg = DeclareLaunchArgument(
        'loop',
        default_value='false',
        description='Whether to loop the replay trace.',
    )
    hold_last_arg = DeclareLaunchArgument(
        'hold_last_command',
        default_value='true',
        description='Whether to keep publishing the last command after replay ends.',
    )

    replay_node = Node(
        package='has_testing',
        executable='command_replay_node',
        name='command_replay_node',
        output='screen',
        parameters=[{
            'trace_file': LaunchConfiguration('trace_file'),
            'trace_name': LaunchConfiguration('trace_name'),
            'start_delay_sec': LaunchConfiguration('start_delay_sec'),
            'loop': LaunchConfiguration('loop'),
            'hold_last_command': LaunchConfiguration('hold_last_command'),
        }],
    )

    return LaunchDescription([
        trace_file_arg,
        trace_name_arg,
        start_delay_arg,
        loop_arg,
        hold_last_arg,
        replay_node,
    ])
