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

# 打印命令帮助
_hps_usage() {
    echo "Usage:"
    echo "  hps run"
    echo "  hps run true"
    echo "  hps run false"
    echo "  hps run --gui true"
    echo "  hps run --gui false"
    echo "  hps build"
    echo "  hps clean"
    echo
    echo "Compatibility:"
    echo "  hps"
    echo "  hps true"
    echo "  hps false"
    echo "  hps --gui true"
    echo "  hps --gui false"
}

# 启动仿真
_hps_run() {
    local use_gui="true"

    if [ $# -eq 1 ]; then
        use_gui="$1"
    elif [ $# -eq 2 ] && [ "$1" = "--gui" ]; then
        use_gui="$2"
    elif [ $# -ne 0 ]; then
        _hps_usage
        return 1
    fi

    ros2 launch hps_bringup launch_hps.launch.py use_gui:=$use_gui
}

# 构建工作空间
_hps_build() {
    (
        cd "${HPS_WS_PATH}" || exit 1
        bash "${SCRIPT_DIR}/build.sh" "$@"
    )
}

# 清理 HPS 相关构建产物
_hps_clean() {
    bash "${SCRIPT_DIR}/clean_build.sh" "$@"
}

# 定义自定义命令
hps() {
    if [ $# -eq 0 ]; then
        _hps_run
        return $?
    fi

    case "$1" in
        run)
            shift
            _hps_run "$@"
            ;;
        build)
            shift
            _hps_build "$@"
            ;;
        clean)
            shift
            _hps_clean "$@"
            ;;
        help|-h|--help)
            _hps_usage
            ;;
        true|false|--gui)
            _hps_run "$@"
            ;;
        *)
            echo "[HPS] unknown command: $1"
            _hps_usage
            return 1
            ;;
    esac
}

echo "[HPS] command loaded: hps"
