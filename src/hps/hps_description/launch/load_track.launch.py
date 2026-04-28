from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import FindPackageShare

import os
import re
import subprocess
import sys
import yaml


TRACK_NAME_PATTERN = re.compile(r'^/(?P<scope>default|user)/(?P<track_id>[A-Za-z0-9_-]+)$')


def _parse_track_locator(track_name: str) -> tuple[str, str]:
    normalized = str(track_name).strip()
    if not normalized:
        return ('default', 'example')

    match = TRACK_NAME_PATTERN.fullmatch(normalized)
    if match:
        return (match.group('scope'), match.group('track_id'))

    if normalized.endswith('_track'):
        normalized = normalized[:-len('_track')]
    return ('default', normalized)


def _load_track_name_from_workspace(default_track_name: str = 'example') -> str:
    # 优先读取 HPS_CONFIG_DIR，其次兼容工作空间新旧目录
    candidate_paths = []
    legacy_config_dir = os.getenv('HPS_CONFIG_DIR')
    if legacy_config_dir:
        candidate_paths.append(os.path.join(legacy_config_dir, 'launch.yaml'))
    ws_path = os.getenv('HPS_WS_PATH')
    if ws_path:
        candidate_paths.append(os.path.join(ws_path, '.config', 'launch.yaml'))
        candidate_paths.append(os.path.join(ws_path, 'config', 'launch.yaml'))

    launch_config_path = next((p for p in candidate_paths if os.path.exists(p)), None)
    if launch_config_path is None:
        print(f'[WARN] 未找到 launch.yaml，使用默认赛道: {default_track_name}', flush=True)
        return default_track_name

    try:
        with open(launch_config_path, 'r', encoding='utf-8') as f:
            launch_config = yaml.safe_load(f) or {}
            track = launch_config.get('track', {}) or {}
            track_name = track.get('name', default_track_name)
            return str(track_name).strip()
    except Exception as e:
        print(f'[WARN] 读取 {launch_config_path} 失败，使用默认赛道 {default_track_name}: {e}', flush=True)
        return default_track_name


def load_track_func(context, *args, **kwargs):
    description_share = FindPackageShare('hps_description').find('hps_description')
    xacro_file = os.path.join(description_share, 'xacro', 'track', 'track.sdf.xacro')

    track_name_arg = LaunchConfiguration('track_name').perform(context)
    track_config_arg = LaunchConfiguration('track_config').perform(context)
    world_name = LaunchConfiguration('world').perform(context)
    entity_name_arg = LaunchConfiguration('entity_name').perform(context)

    if not os.path.exists(xacro_file):
        print(f'[ERROR] xacro 文件不存在: {xacro_file}', flush=True)
        sys.exit(1)

    # 计算赛道配置文件路径
    if track_config_arg:
        track_config = track_config_arg
        if not os.path.isabs(track_config):
            track_config = os.path.abspath(track_config)
        if not os.path.exists(track_config):
            print(f'[ERROR] 赛道配置文件不存在: {track_config}', flush=True)
            sys.exit(1)
    else:
        if track_name_arg:
            track_name = str(track_name_arg).strip()
        else:
            track_name = _load_track_name_from_workspace(default_track_name='example')

        track_scope, track_id = _parse_track_locator(track_name)
        track_config = os.path.join(description_share, 'tracks', track_scope, f'{track_id}.yaml')
        if not os.path.exists(track_config):
            print(f'[ERROR] 赛道参数文件不存在: {track_config}', flush=True)
            sys.exit(1)

    # 读取 YAML，决定实体名（优先 launch 参数 entity_name）
    try:
        with open(track_config, 'r', encoding='utf-8') as f:
            track_cfg = yaml.safe_load(f) or {}
    except Exception as e:
        print(f'[ERROR] 读取赛道参数文件失败: {track_config}: {e}', flush=True)
        sys.exit(1)

    if entity_name_arg:
        entity_name = entity_name_arg
    else:
        entity_name = str(track_cfg.get('track_name', os.path.splitext(os.path.basename(track_config))[0]))

    # xacro 生成赛道 sdf 字符串
    try:
        xacro_result = subprocess.run(
            ['xacro', xacro_file, f'config_file:={track_config}'],
            check=True,
            capture_output=True,
            text=True,
        )
    except subprocess.CalledProcessError as e:
        print('[ERROR] xacro 生成 Track SDF 失败', flush=True)
        if e.stderr:
            print(e.stderr, flush=True)
        sys.exit(1)

    sdf_string = xacro_result.stdout.strip()
    if not sdf_string:
        print('[ERROR] xacro 输出为空，无法加载赛道', flush=True)
        sys.exit(1)

    load_track = ExecuteProcess(
        cmd=[
            'ros2', 'run', 'ros_gz_sim', 'create',
            '-world', world_name,
            '-string', sdf_string,
            '-name', entity_name,
            '-allow_renaming',
        ],
        output='screen'
    )

    return [load_track]


def generate_launch_description():
    ld = LaunchDescription()
    ld.add_action(DeclareLaunchArgument('track_name', default_value=''))
    ld.add_action(DeclareLaunchArgument('track_config', default_value=''))
    ld.add_action(DeclareLaunchArgument('world', default_value='default_world'))
    ld.add_action(DeclareLaunchArgument('entity_name', default_value=''))
    ld.add_action(OpaqueFunction(function=load_track_func))
    return ld
