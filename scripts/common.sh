#!/bin/bash

HAS_SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
HAS_WS_DEFAULT="$(cd "${HAS_SCRIPT_DIR}/.." && pwd)"

# common.sh 会被 setup.sh source 到用户当前 shell，不能在这里全局开启 strict mode。
# strict mode 只应当由真正独立执行的脚本（has.sh / tasks/*.sh）自行控制。

has_disable_nounset() {
  if [[ $- == *u* ]]; then
    HAS_NOUNSET_WAS_ENABLED=1
    set +u
  else
    HAS_NOUNSET_WAS_ENABLED=0
  fi
}

has_restore_nounset() {
  if [ "${HAS_NOUNSET_WAS_ENABLED:-0}" -eq 1 ]; then
    set -u
  fi
  unset HAS_NOUNSET_WAS_ENABLED
}

# 统一日志前缀，方便从 build / run 输出中快速定位 HAS 自身脚本信息。
has_log() {
  echo "[HAS] $*"
}

has_error() {
  echo "[HAS][ERROR] $*" >&2
}

# 运行前做轻量依赖检查，避免在更深层命令里才报错。
has_require_command() {
  local command_name="$1"
  if ! command -v "${command_name}" >/dev/null 2>&1; then
    has_error "missing command: ${command_name}"
    return 1
  fi
}

has_init_default_env() {
  # 这些目录属于运行期用户态目录，允许脚本按需自动创建。
  export HAS_WS_PATH="${HAS_WS_PATH:-${HAS_WS_DEFAULT}}"
  mkdir -p "${HAS_WS_PATH}/.config/rqt" "${HAS_WS_PATH}/.sim_log"
  export HAS_CONFIG_DIR="${HAS_CONFIG_DIR:-${HAS_WS_PATH}/.config}"
  # rqt 专属 XDG 配置目录。只对 rqt 子进程注入 XDG_CONFIG_HOME（见
  # has_bringup/launch/launch_has.launch.py），不再全局重定向，避免其它
  # 应用（VS Code、浏览器、ibus 等）的用户配置被吸入仓库。
  export HAS_RQT_CONFIG_DIR="${HAS_RQT_CONFIG_DIR:-${HAS_CONFIG_DIR}/rqt}"
  export HAS_LOG_DIR="${HAS_LOG_DIR:-${HAS_WS_PATH}/.sim_log}"
  # ROS 日志格式统一（可被外部覆盖）：去重双标签 + 去掉不可读 epoch 时间，颜色分级
  if [ -z "${RCUTILS_CONSOLE_OUTPUT_FORMAT+x}" ]; then
    export RCUTILS_CONSOLE_OUTPUT_FORMAT='[{severity}] [{name}]: {message}'
  fi
  if [ -z "${RCUTILS_COLORIZED_OUTPUT+x}" ]; then
    export RCUTILS_COLORIZED_OUTPUT=1
  fi
}

has_source_ros_base() {
  # 如果用户外部已经 source 过 ROS，这里不重复覆盖环境。
  if command -v ros2 >/dev/null 2>&1; then
    return 0
  fi

  if [ -n "${ROS_DISTRO:-}" ] && [ -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]; then
    # 外部 setup 脚本可能引用未定义变量，因此暂时关闭 nounset。
    has_disable_nounset
    # shellcheck disable=SC1090
    source "/opt/ros/${ROS_DISTRO}/setup.bash"
    has_restore_nounset
    return 0
  fi

  if [ -f "/opt/ros/humble/setup.bash" ]; then
    # Humble 是当前项目默认目标版本，作为最后兜底。
    has_disable_nounset
    # shellcheck disable=SC1091
    source "/opt/ros/humble/setup.bash"
    has_restore_nounset
    return 0
  fi

  has_error "ROS 2 environment not found. Please source your ROS 2 setup.bash first."
  return 1
}

has_source_workspace_if_available() {
  if [ -f "${HAS_WS_PATH}/install/setup.bash" ]; then
    # workspace overlay 存在时再叠加，这样首次 build 前也能正常 source setup.sh。
    has_disable_nounset
    # shellcheck disable=SC1090
    source "${HAS_WS_PATH}/install/setup.bash"
    has_restore_nounset
  fi
}
