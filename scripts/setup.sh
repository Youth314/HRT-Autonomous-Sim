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

# 创建必要的目录
mkdir -p "$HPS_CONFIG_DIR" "$XDG_CONFIG_HOME" "$HPS_LOG_DIR"

# 输出环境变量以供调试
echo "[HPS] Workspace path: $HPS_WS_PATH"
echo "[HPS] Config directory: $HPS_CONFIG_DIR"
echo "[HPS] XDG_CONFIG_HOME: $XDG_CONFIG_HOME"
echo "[HPS] Log directory: $HPS_LOG_DIR"

# 导入依赖项 
vcs import src < dependency.repos
