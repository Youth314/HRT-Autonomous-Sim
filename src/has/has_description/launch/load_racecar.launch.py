from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, LogInfo,
                            OpaqueFunction, RegisterEventHandler, Shutdown)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import FindPackageShare

import os
import subprocess
import sys
import yaml


def load_start_pose():
    # 默认起始位姿（当 launch.yaml 不存在或读取失败时使用）
    start_pose = {
        'x': 0.0,
        'y': 0.0,
        'z': 0.0,
        'roll': 0.0,
        'pitch': 0.0,
        'yaw': 0.0,
    }

    # 优先读取 HAS_CONFIG_DIR，其次兼容工作空间新旧目录
    candidate_paths = []
    legacy_config_dir = os.getenv('HAS_CONFIG_DIR')
    if legacy_config_dir:
        candidate_paths.append(os.path.join(legacy_config_dir, 'launch.yaml'))
    ws_path = os.getenv('HAS_WS_PATH')
    if ws_path:
        candidate_paths.append(os.path.join(ws_path, '.config', 'launch.yaml'))
        candidate_paths.append(os.path.join(ws_path, 'config', 'launch.yaml'))

    launch_config_path = next((p for p in candidate_paths if os.path.exists(p)), None)
    if launch_config_path is None:
        print('[WARN] 未找到 launch.yaml，racecar 使用默认 start_pose', flush=True)
        return start_pose

    try:
        with open(launch_config_path, 'r', encoding='utf-8') as f:
            launch_config = yaml.safe_load(f) or {}
            cfg_start_pose = (launch_config.get('track', {}) or {}).get('start_pose', {}) or {}
            for key in start_pose:
                start_pose[key] = float(cfg_start_pose.get(key, start_pose[key]))
    except Exception as e:
        print(f'[WARN] 读取 {launch_config_path} 失败，racecar 使用默认 start_pose: {e}', flush=True)

    return start_pose


def on_create_exit(event, context):
    """ros_gz_sim create 退出码非 0 时显性失败：报错并中止启动。

    不设 -allow_renaming：实体重名（旧世界残留/重复启动）是错误而非
    可静默降级的场景，racecar_0 只掩盖根因。
    """
    if event.returncode != 0:
        return [
            LogInfo(msg=f'[ERROR] racecar 实体创建失败（退出码 {event.returncode}），'
                        '可能世界中已存在同名实体或 create 服务异常，启动中止。'),
            Shutdown(reason='racecar entity creation failed'),
        ]
    return []


def load_racecar_func(context, *args, **kwargs):
    # 包安装目录下的 xacro 路径
    description_share = FindPackageShare('has_description').find('has_description')
    xacro_file = os.path.join(description_share, 'xacro', 'racecar', 'racecar.sdf.xacro')

    # launch 参数
    racecar_config = LaunchConfiguration('racecar_config').perform(context)
    world_name = LaunchConfiguration('world').perform(context)
    entity_name = LaunchConfiguration('entity_name').perform(context)

    if not os.path.exists(xacro_file):
        print(f'[ERROR] xacro 文件不存在: {xacro_file}', flush=True)
        sys.exit(1)

    # xacro.load_yaml 对路径敏感，统一转绝对路径
    if not os.path.isabs(racecar_config):
        racecar_config = os.path.abspath(racecar_config)
    if not os.path.exists(racecar_config):
        print(f'[ERROR] racecar 配置文件不存在: {racecar_config}', flush=True)
        sys.exit(1)

    # 通过 xacro 生成 sdf 字符串
    try:
        xacro_result = subprocess.run(
            ['xacro', xacro_file, f'config_file:={racecar_config}'],
            check=True,
            capture_output=True,
            text=True,
        )
    except subprocess.CalledProcessError as e:
        print('[ERROR] xacro 生成 SDF 失败', flush=True)
        if e.stderr:
            print(e.stderr, flush=True)
        sys.exit(1)

    sdf_string = xacro_result.stdout.strip()
    if not sdf_string:
        print('[ERROR] xacro 输出为空，无法加载 racecar', flush=True)
        sys.exit(1)

    # 从 launch.yaml 读取赛道起点作为赛车 spawn 位姿
    start_pose = load_start_pose()

    # 调用 ros_gz_sim create 生成实体；不设 -allow_renaming，
    # 重名（旧世界残留/重复启动）会直接失败并经 on_create_exit 显性报错。
    load_racecar = ExecuteProcess(
        cmd=[
            'ros2', 'run', 'ros_gz_sim', 'create',
            '-world', world_name,
            '-string', sdf_string,
            '-name', entity_name,
            '-x', str(start_pose['x']),
            '-y', str(start_pose['y']),
            '-z', str(start_pose['z']),
            '-R', str(start_pose['roll']),
            '-P', str(start_pose['pitch']),
            '-Y', str(start_pose['yaw']),
        ],
        output='screen'
    )

    # create 进程退出时检查结果：失败则中止 launch（排查重复实体/服务异常）
    check_create = RegisterEventHandler(
        OnProcessExit(target_action=load_racecar, on_exit=on_create_exit)
    )

    return [load_racecar, check_create]


def generate_launch_description():
    description_share = FindPackageShare('has_description').find('has_description')
    default_racecar_config = os.path.join(description_share, 'config', 'racecar.yaml')

    ld = LaunchDescription()
    ld.add_action(DeclareLaunchArgument('racecar_config', default_value=default_racecar_config))
    ld.add_action(DeclareLaunchArgument('world', default_value='default_world'))
    ld.add_action(DeclareLaunchArgument('entity_name', default_value='racecar'))
    ld.add_action(OpaqueFunction(function=load_racecar_func))
    return ld
