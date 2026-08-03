#!/bin/bash

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/common.sh"

# setup.sh 的职责只有两件事：准备环境、在当前 shell 注册 hps 命令。
hps_init_default_env
hps_source_ros_base
hps_source_workspace_if_available

hps_log "Workspace path: ${HPS_WS_PATH}"
hps_log "Config directory: ${HPS_CONFIG_DIR}"
hps_log "XDG_CONFIG_HOME: ${XDG_CONFIG_HOME}"
hps_log "Log directory: ${HPS_LOG_DIR}"

# 运行依赖检查（幂等，仅提示不自动安装）：
# rqt 插件加载 qdarkstyle 作为 UI 基底主题，缺失时退化为仅覆盖层样式。
if ! python3 -c "import qdarkstyle" >/dev/null 2>&1; then
    hps_log "WARN: qdarkstyle 未安装，UI 主题将退化为覆盖层样式。安装：pip install qdarkstyle"
fi

hps() {
    # hps 必须是 shell function，才能复用当前 shell 环境变量。
    bash "${SCRIPT_DIR}/hps.sh" "$@"
}

hps_log "command loaded: hps"
