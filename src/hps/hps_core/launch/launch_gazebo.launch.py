from launch import LaunchDescription
from launch.actions import OpaqueFunction, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
import os
import yaml

def launch_gazebo_func(context, *args, **kwargs):
    # 获取工作空间路径
    ws_path = os.getenv('HPS_WS_PATH')
    if not ws_path:
        print("[ERROR] HPS_WS_PATH 未设置，请先运行 source scripts/setup_envs.sh", flush=True)
        import sys; sys.exit(1)

    # 加载 world 文件配置
    gazebo_yaml = os.path.join(
        FindPackageShare('hps_core').find('hps_core'),
        'config',
        'gazebo.yaml'
    )
    try:
        with open(gazebo_yaml, 'r') as f:
            config = yaml.safe_load(f)
            world_file = config.get('world', 'base.sdf')
            world_file_path = os.path.join(
                FindPackageShare('hps_gazebo').find('hps_gazebo'),
                'worlds',
                world_file
            )
            # print(f"[INFO] 使用 Gazebo world 文件: {world_file_path}", flush=True)
    except Exception as e:
        print(f"[ERROR] 读取 {gazebo_yaml} 出错: {e}", flush=True)
        import sys; sys.exit(1)

    # 加载日志输出程度（优先 HPS_CONFIG_DIR，其次兼容旧路径）
    launch_yaml_candidates = []
    config_dir = os.getenv('HPS_CONFIG_DIR')
    if config_dir:
        launch_yaml_candidates.append(os.path.join(config_dir, 'launch.yaml'))
    launch_yaml_candidates.append(os.path.join(ws_path, '.config', 'launch.yaml'))
    launch_yaml_candidates.append(os.path.join(ws_path, 'config', 'launch.yaml'))

    launch_yaml = next((p for p in launch_yaml_candidates if os.path.exists(p)), launch_yaml_candidates[0])
    gazebo_log = False
    try:
        with open(launch_yaml, 'r') as f:
            launch_config = yaml.safe_load(f)
            gazebo_log = launch_config.get('gazebo_log', False)
    except Exception as e:
        print(f"[WARN] 读取 {launch_yaml} 出错: {e}", flush=True)

    # 构建 gz_args 列表
    gz_args_list = [world_file_path, '-v', '4' if gazebo_log else '1']

    # 找到 ros_gz_sim 的 launch 文件
    ros_gz_launch = os.path.join(
        FindPackageShare('ros_gz_sim').find('ros_gz_sim'),
        'launch',
        'gz_sim.launch.py'
    )
    # 用 ros_gz_sim 的 launch 文件来启动 Gazebo 仿真环境
    # 由于 ros_gz_sim 的 launch 文件中有 Gazebo 关闭即发送关闭信号的逻辑
    # 而 IncludeLaunchDescription 实际上是将子 launch 文件的 actions 组合进来
    # 所以这个关闭信号会被传递到整个 launch 系统，导致整个 launch 被关闭
    # 这里我们借用了这个特性，将仿真系统的生命周期和 Gazebo 绑定在一起。
    # 但之后如果需要在Gazebo之外运行其他逻辑，就要对这里进行修改。可以考虑使用 ExecuteProcess 来单独启动 Gazebo 。
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(ros_gz_launch),
        launch_arguments={'gz_args': ' '.join(gz_args_list), 'on_exit_shutdown': 'true'}.items()
    )

    return [gazebo]


def generate_launch_description():
    ld = LaunchDescription()
    ld.add_action(OpaqueFunction(function=launch_gazebo_func))
    return ld
