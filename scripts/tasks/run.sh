#!/bin/bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/../common.sh"

main() {
  has_init_default_env
  has_source_ros_base
  has_source_workspace_if_available
  has_require_command ros2

  # 这里只保留当前项目已经公开支持的启动参数，避免 run 接口膨胀。
  local use_gui="true"

  if [ "$#" -eq 1 ]; then
    use_gui="$1"
  elif [ "$#" -eq 2 ] && [ "$1" = "--gui" ]; then
    use_gui="$2"
  elif [ "$#" -ne 0 ]; then
    has_error "invalid arguments for run"
    bash "${SCRIPT_DIR}/../has.sh" help
    return 1
  fi

  cd "${HAS_WS_PATH}"
  # 真正的启动逻辑仍交给 ROS launch 文件，脚本层只负责参数透传。
  ros2 launch has_bringup launch_has.launch.py use_gui:=${use_gui}
}

main "$@"
