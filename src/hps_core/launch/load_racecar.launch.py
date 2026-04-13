from launch import LaunchDescription
from launch.actions import ExecuteProcess, OpaqueFunction
from launch_ros.substitutions import FindPackageShare

import os
import yaml

def spawn_racecar_func(context, *args, **kwargs):
    # 配置文件目录
    config_dir = os.getenv('HPS_CONFIG_DIR')
    if not config_dir:
        print("[ERROR] HPS_CONFIG_DIR 未设置，请先运行 source scripts/setup_envs.sh 设置环境变量", flush=True)
        import sys; sys.exit(1)

    # 配置文件路径
    launch_config_path = os.path.join(config_dir, 'launch.yaml')

    # 从配置文件中读取参数
    track_name = 'example'  # 默认赛车名称
    try:
        with open(launch_config_path, 'r') as f:
            launch_config = yaml.safe_load(f)
            track = launch_config.get('track', {})
            if isinstance(track, dict):
                track_name = track.get('name', track_name)
                start_x = track.get('start_pose', {}).get('x', 0.0)
                start_y = track.get('start_pose', {}).get('y', 0.0)
                start_z = track.get('start_pose', {}).get('z', 0.0)
                start_roll = track.get('start_pose', {}).get('roll', 0.0)
                start_pitch = track.get('start_pose', {}).get('pitch', 0.0)
                start_yaw = track.get('start_pose', {}).get('yaw', 0.0)
    except Exception as e:
        print(f"[ERROR] 读取 {launch_config_path} 出错: {e}", flush=True)
        import sys
        sys.exit(1)

    # racecar.sdf 文件路径
    racecar_sdf_path = os.path.join(
        FindPackageShare('hps_description').find('hps_description'),
        'models', 'racecar', 'model.sdf'
    )
    if not os.path.exists(racecar_sdf_path):
        print(f"[ERROR] 赛车文件 {racecar_sdf_path} 不存在，请检查配置文件中的 racecar 参数是否正确", flush=True)
        import sys; sys.exit(1)

    # 生成赛车实体
    spawn_racecar = ExecuteProcess(
        cmd=[
            'ros2', 'run', 'ros_gz_sim', 'create',
            '-world', 'default_world',
            '-file', racecar_sdf_path,
            '-x', str(start_x),
            '-y', str(start_y),
            '-z', str(start_z),
            '-R', str(start_roll),
            '-P', str(start_pitch),
            '-Y', str(start_yaw),
            '-name', 'racecar',
            '-allow_renaming'
        ],
        output='screen'
    )

    return [spawn_racecar]

def generate_launch_description():
    ld = LaunchDescription()
    ld.add_action(OpaqueFunction(function=spawn_racecar_func))
    return ld