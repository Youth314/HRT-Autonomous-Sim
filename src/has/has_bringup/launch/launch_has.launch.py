from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, DeclareLaunchArgument, OpaqueFunction, LogInfo, Shutdown
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, EnvironmentVariable
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource

import os
import yaml

def load_default_use_gui():
    """从 config/launch.yaml 读取默认值"""
    pkg_share = FindPackageShare('has_bringup').find('has_bringup')
    yaml_path = os.path.join(pkg_share, 'config', 'launch.yaml')

    if not os.path.exists(yaml_path):
        return 'true'

    with open(yaml_path, 'r') as f:
        data = yaml.safe_load(f)

    return str(data.get('use_gui', True)).lower()

def check_env(context, *args, **kwargs):
    """检查环境变量，如果未设置就触发 launch 停止"""
    required_envs = ['HAS_WS_PATH', 'HAS_CONFIG_DIR', 'HAS_LOG_DIR']
    missing = [e for e in required_envs if not os.getenv(e)]
    actions = []
    if missing:
        # 打印错误信息
        actions.append(LogInfo(msg=f"[ERROR] 以下环境变量未设置: {', '.join(missing)}"))
        # 停止 launch
        actions.append(Shutdown(reason="Missing required environment variables"))
    return actions

def get_rqt_xdg_config_dir():
    """rqt 专属 XDG 配置目录（路径须来自 HAS_CONFIG_DIR）。

    仅对 rqt 进程注入 XDG_CONFIG_HOME，隔离其 QSettings 配置。
    """
    rqt_config_dir = os.environ.get('HAS_RQT_CONFIG_DIR')
    if not rqt_config_dir:
        has_config_dir = os.environ.get('HAS_CONFIG_DIR')
        if has_config_dir:
            rqt_config_dir = os.path.join(has_config_dir, 'rqt')
    return rqt_config_dir

def generate_launch_description():
    ld = LaunchDescription()
    # 添加环境变量检查
    ld.add_action(OpaqueFunction(function=check_env))

    # 从 YAML 读取默认值
    default_use_gui = load_default_use_gui()

    # 声明 launch 参数
    use_gui_arg = DeclareLaunchArgument(
        'use_gui',
        default_value=default_use_gui,
        description='Whether to launch GUI'
    )
    ld.add_action(use_gui_arg)

    # has_core
    launch_core = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('has_core'),
                'launch/has_core.launch.py'
            ])
        ),
        condition=UnlessCondition(LaunchConfiguration('use_gui')) # 如果不 use_gui，则直接启动核心，否则交给 GUI 来启动核心
    )
    ld.add_action(launch_core)

    # 随机发车位姿节点：GUI 模式会话级常驻（按钮每点一次调一次服务，覆写
    # launch.yaml 的 track.start_pose）。launch 内无法可靠做"先写盘再放行"的屏障
    # （Humble OpaqueFunction 不支持 async，同步阻塞会饿死事件循环），因此随机化
    # 统一由调用方在启动核心前显式触发；headless 由 agent 自行 ros2 run 本节点。
    randomize_node = Node(
        package='has_core',
        executable='randomize_start_pose_node',
        name='randomize_start_pose_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_gui'))
    )
    ld.add_action(randomize_node)

    # GUI
    rqt_env = {}
    rqt_xdg_config_dir = get_rqt_xdg_config_dir()
    if rqt_xdg_config_dir:
        rqt_env['XDG_CONFIG_HOME'] = rqt_xdg_config_dir
    has_rqt_launch = ExecuteProcess(
        cmd=['rqt', '--standalone', 'has_rqt_launch.has_rqt_launch_plugin.HasRqtLaunchPlugin', '-ht'], # -ht 表示隐藏工具栏
        output='screen',
        additional_env=rqt_env,
        condition=IfCondition(LaunchConfiguration('use_gui')),
        # rqt 窗口关闭 = 外层 launch 整体退出（否则外壳与本层常驻节点
        # randomize_start_pose_node 会残留，二次启动出现双实例）
        on_exit=Shutdown()
    )
    ld.add_action(has_rqt_launch)

    return ld