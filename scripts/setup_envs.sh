#!/bin/bash

# 获取当前脚本所在目录
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# workspace 根目录
DEFAULT_WS_PATH="$(cd "${SCRIPT_DIR}/.." && pwd)"

# 配置文件目录
DEFAULT_CONFIG_DIR="$(cd ${DEFAULT_WS_PATH}/config && pwd)"

# 仅在未设置时使用默认值
export HPS_WS_PATH="${HPS_WS_PATH:-$DEFAULT_WS_PATH}"
export HPS_CONFIG_DIR="${HPS_CONFIG_DIR:-$DEFAULT_CONFIG_DIR}"

echo "[HPS] Workspace path: $HPS_WS_PATH"
echo "[HPS] Config directory: $HPS_CONFIG_DIR"