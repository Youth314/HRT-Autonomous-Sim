from launch import LaunchDescription
from launch.actions import ExecuteProcess, OpaqueFunction
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution

import os
import yaml

def spawn_track(context, *args, **kwargs):
    # 配置文件路径
    config_dir = os.getenv('HPS_CONFIG_DIR')
    if not config_dir:
        print("[ERROR] HPS_CONFIG_DIR 未设置，请先运行 source scripts/setup_envs.sh 设置环境变量", flush=True)
        import sys; sys.exit(1)

    # 启动配置
    launch_config_path = os.path.join(config_dir, 'launch.yaml')

    # 从配置文件中读取参数
    track_name = 'example'  # 默认赛道名称
    try:
        with open(launch_config_path, 'r') as f:
            launch_config = yaml.safe_load(f)
            track = launch_config.get('track', {})
            if isinstance(track, dict):
                track_name = track.get('name', 'example')
    except Exception as e:
        print(f"[ERROR] 读取 {launch_config_path} 出错: {e}", flush=True)
        import sys; sys.exit(1)

    # track.sdf 文件路径
    track_sdf_path = os.path.join(
        FindPackageShare('hps_description').find('hps_description'),
        'models', 'tracks', f'{track_name}' + '_track', 'model.sdf'
    )
    if not os.path.exists(track_sdf_path):
        print(f"[ERROR] 赛道文件 {track_sdf_path} 不存在，请检查配置文件中的 track 参数是否正确", flush=True)
        import sys; sys.exit(1)

    # 生成赛道实体
    spawn_track = ExecuteProcess(
        cmd=['ros2', 'run', 'ros_gz_sim', 'create',
            '-world', 'default_world',
            '-file', track_sdf_path],
        output='screen'
    )

    return [spawn_track]

def generate_launch_description():
    ld = LaunchDescription()
    ld.add_action(OpaqueFunction(function=spawn_track))
    return ld
