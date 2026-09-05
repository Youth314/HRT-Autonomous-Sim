#!/bin/bash

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/common.sh"

# setup.sh 的职责只有两件事：准备环境、在当前 shell 注册 has 命令。
has_init_default_env
has_source_ros_base
has_source_workspace_if_available

has_log "Workspace path: ${HAS_WS_PATH}"
has_log "Config directory: ${HAS_CONFIG_DIR}"
has_log "RQT config directory: ${HAS_RQT_CONFIG_DIR}"
has_log "Log directory: ${HAS_LOG_DIR}"

has() {
    # has 必须是 shell function，才能复用当前 shell 环境变量。
    bash "${SCRIPT_DIR}/has.sh" "$@"
}

has_log "command loaded: has"
