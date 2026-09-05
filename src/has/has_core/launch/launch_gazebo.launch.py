from launch import LaunchDescription
from launch.actions import OpaqueFunction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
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


def _resolve_track_config(description_share: str) -> str:
    if not description_share:
        return ''

    track_name = _load_track_name_from_workspace(default_track_name='example')
    track_scope, track_id = _parse_track_locator(track_name)
    # xacro.load_yaml 底层是 PyYAML，JSON 是 YAML 的合法子集，可直接加载 track.json（唯一信源）
    track_config = os.path.join(description_share, 'tracks', track_scope, f'{track_id}.track.json')

    if not os.path.exists(track_config):
        print(f'[ERROR] 赛道参数文件不存在: {track_config}', flush=True)
        return ''

    return track_config


def launch_gazebo_func(context, *args, **kwargs):
    ws_path = os.getenv('HAS_WS_PATH')
    if not ws_path:
        print("[ERROR] HAS_WS_PATH 未设置，请先运行 source scripts/setup_envs.sh", flush=True)
        sys.exit(1)

    description_share = FindPackageShare('has_description').find('has_description')

    # 加载日志输出程度（优先 HAS_CONFIG_DIR，其次兼容旧路径）
    launch_yaml_candidates = []
    config_dir = os.getenv('HAS_CONFIG_DIR')
    if config_dir:
        launch_yaml_candidates.append(os.path.join(config_dir, 'launch.yaml'))
    launch_yaml_candidates.append(os.path.join(ws_path, '.config', 'launch.yaml'))
    launch_yaml_candidates.append(os.path.join(ws_path, 'config', 'launch.yaml'))

    launch_yaml = next((p for p in launch_yaml_candidates if os.path.exists(p)), launch_yaml_candidates[0])
    gazebo_log = False
    gazebo_auto_run = False
    gazebo_headless = False
    try:
        with open(launch_yaml, 'r') as f:
            launch_config = yaml.safe_load(f)
            gazebo_log = launch_config.get('gazebo_log', False)
            gazebo_auto_run = launch_config.get('gazebo_auto_run', False)
            gazebo_headless = launch_config.get('gazebo_headless', False)
    except Exception as e:
        print(f"[WARN] 读取 {launch_yaml} 出错: {e}", flush=True)

    # 解析 track config 路径
    track_config = _resolve_track_config(description_share)

    # xacro 生成 world SDF
    xacro_file = os.path.join(description_share, 'worlds', 'base.sdf.xacro')
    if not os.path.exists(xacro_file):
        print(f'[ERROR] xacro 文件不存在: {xacro_file}', flush=True)
        sys.exit(1)

    xacro_cmd = ['xacro', xacro_file]
    if track_config and os.path.isfile(track_config):
        xacro_cmd.append(f'track_config:={track_config}')
    else:
        print(f'[WARN] track config 未找到，跳过锥桶生成: {track_config}', flush=True)

    # Gazebo 双版本门控：Humble=fortress(ignition 前缀)，Jazzy=harmonic(gz 前缀)
    gz_flavor = 'harmonic' if os.environ.get('ROS_DISTRO', '') == 'jazzy' else 'fortress'
    xacro_cmd.append(f'gz_flavor:={gz_flavor}')

    try:
        xacro_result = subprocess.run(
            xacro_cmd,
            check=True,
            capture_output=True,
            text=True,
        )
    except subprocess.CalledProcessError as e:
        print('[ERROR] xacro 生成 World SDF 失败', flush=True)
        if e.stderr:
            print(e.stderr, flush=True)
        sys.exit(1)

    generated_sdf = xacro_result.stdout.strip()
    if not generated_sdf:
        print('[ERROR] xacro 输出为空，无法加载 World', flush=True)
        sys.exit(1)

    # 写临时 world 文件
    log_dir = os.getenv('HAS_LOG_DIR', os.path.join(ws_path, '.sim_log'))
    os.makedirs(log_dir, exist_ok=True)
    temp_world_path = os.path.join(log_dir, 'generated_world.sdf')
    with open(temp_world_path, 'w') as f:
        f.write(generated_sdf)
    print(f'[INFO] 已生成 world 文件: {temp_world_path}', flush=True)

    # 构建 gz_args 列表
    gz_args_list = [temp_world_path, '-v', '4' if gazebo_log else '1']
    if gazebo_auto_run:
        # -r：启动后自动开始仿真，无需手动点击 Gazebo 播放按钮
        gz_args_list.append('-r')
    if gazebo_headless:
        # -s：无头模式（server only），不启动 Gazebo GUI 窗口
        gz_args_list.append('-s')
        # 无 DISPLAY 环境（如 CI/SSH 会话）下 server 初始化渲染引擎会因 GLX 失败退出，
        # 附加 EGL 无头渲染（--headless-rendering）；有 DISPLAY 时保持原行为
        if not os.environ.get('DISPLAY'):
            gz_args_list.append('--headless-rendering')

    # 找到 ros_gz_sim 的 launch 文件
    ros_gz_launch = os.path.join(
        FindPackageShare('ros_gz_sim').find('ros_gz_sim'),
        'launch',
        'gz_sim.launch.py'
    )
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(ros_gz_launch),
        launch_arguments={'gz_args': ' '.join(gz_args_list), 'on_exit_shutdown': 'true'}.items()
    )

    return [gazebo]


def generate_launch_description():
    ld = LaunchDescription()
    ld.add_action(OpaqueFunction(function=launch_gazebo_func))
    return ld
