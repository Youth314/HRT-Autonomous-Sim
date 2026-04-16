from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.actions import EmitEvent, IncludeLaunchDescription, ExecuteProcess
from launch.substitutions import PathJoinSubstitution

from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource

import os

def generate_launch_description():
    ld = LaunchDescription()

    # hps_core_node
    hps_core_node = Node(
        package='hps_core',
        executable='hps_core_node',
        name='hps_core_node',
        output='screen',
        # 设定当 hps_core_node 退出时，触发 Shutdown 事件，关闭整个仿真系统
        on_exit=EmitEvent(event=Shutdown(reason="Hps core node exited, shutting down simulation"))
    )
    ld.add_action(hps_core_node)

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
