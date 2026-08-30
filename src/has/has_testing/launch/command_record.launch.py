from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    subscribe_topic_arg = DeclareLaunchArgument(
        'subscribe_topic',
        default_value='/command',
        description='ROS topic to record command messages from.',
    )
    output_file_arg = DeclareLaunchArgument(
        'output_file',
        default_value='',
        description='Absolute or relative CSV output path. If set, it overrides output_dir/output_name.',
    )
    output_dir_arg = DeclareLaunchArgument(
        'output_dir',
        default_value='./recorded_traces',
        description='Directory used when output_file is empty.',
    )
    output_name_arg = DeclareLaunchArgument(
        'output_name',
        default_value='',
        description='Output file name without or with .csv suffix. If empty, a timestamp name is used.',
    )
    overwrite_arg = DeclareLaunchArgument(
        'overwrite',
        default_value='false',
        description='Whether to overwrite an existing output file.',
    )

    recorder_node = Node(
        package='has_testing',
        executable='command_recorder_node',
        name='command_recorder_node',
        output='screen',
        parameters=[{
            'subscribe_topic': LaunchConfiguration('subscribe_topic'),
            'output_file': LaunchConfiguration('output_file'),
            'output_dir': LaunchConfiguration('output_dir'),
            'output_name': LaunchConfiguration('output_name'),
            'overwrite': LaunchConfiguration('overwrite'),
        }],
    )

    return LaunchDescription([
        subscribe_topic_arg,
        output_file_arg,
        output_dir_arg,
        output_name_arg,
        overwrite_arg,
        recorder_node,
    ])
