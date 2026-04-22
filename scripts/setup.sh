#!/bin/bash

# 获取当前脚本所在目录
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# workspace 根目录
DEFAULT_WS_PATH="$(cd "${SCRIPT_DIR}/.." && pwd)"

# 配置文件目录
DEFAULT_CONFIG_DIR="$(cd ${DEFAULT_WS_PATH}/.config && pwd)"

# 日志文件目录
DEFAULT_LOG_DIR="$(cd ${DEFAULT_WS_PATH}/.sim_log && pwd)"

# XDG_CONFIG_HOME 目录（用来隔离 rqt 配置）
DEFAULT_XDG_CONFIG_HOME="${DEFAULT_CONFIG_DIR}/xdg_config_home"

# 仅在未设置时使用默认值
export HPS_WS_PATH="${HPS_WS_PATH:-$DEFAULT_WS_PATH}"
export HPS_CONFIG_DIR="${HPS_CONFIG_DIR:-$DEFAULT_CONFIG_DIR}"
export XDG_CONFIG_HOME="${XDG_CONFIG_HOME:-$DEFAULT_XDG_CONFIG_HOME}"
export HPS_LOG_DIR="${HPS_LOG_DIR:-$DEFAULT_LOG_DIR}"

# 输出环境变量以供调试
echo "[HPS] Workspace path: $HPS_WS_PATH"
echo "[HPS] Config directory: $HPS_CONFIG_DIR"
echo "[HPS] XDG_CONFIG_HOME: $XDG_CONFIG_HOME"
echo "[HPS] Log directory: $HPS_LOG_DIR"

# source ROS 2 环境
source "${HPS_WS_PATH}/install/setup.bash"

# 定义自定义命令
hps() {
    local use_gui="true"

    # 支持：
    # hps
    # hps true
    # hps false
    # hps --gui true
    # hps --gui false

    if [ $# -eq 1 ]; then
        use_gui="$1"
    elif [ $# -eq 2 ] && [ "$1" = "--gui" ]; then
        use_gui="$2"
    elif [ $# -ne 0 ]; then
        echo "Usage:"
        echo "  hps"
        echo "  hps true"
        echo "  hps false"
        echo "  hps --gui true"
        echo "  hps --gui false"
        return 1
    fi

    ros2 launch hps_bringup launch_hps.launch.py use_gui:=$use_gui
}

echo "[HPS] command loaded: hps"
