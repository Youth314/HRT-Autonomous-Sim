#!/bin/bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/../common.sh"

main() {
  hps_init_default_env
  hps_source_ros_base
  hps_source_workspace_if_available
  hps_require_command ros2

  # 这里只保留当前项目已经公开支持的启动参数，避免 run 接口膨胀。
  local use_gui="true"

  if [ "$#" -eq 1 ]; then
    use_gui="$1"
  elif [ "$#" -eq 2 ] && [ "$1" = "--gui" ]; then
    use_gui="$2"
  elif [ "$#" -ne 0 ]; then
    hps_error "invalid arguments for run"
    bash "${SCRIPT_DIR}/../hps.sh" help
    return 1
  fi

  cd "${HPS_WS_PATH}"
  # 真正的启动逻辑仍交给 ROS launch 文件，脚本层只负责参数透传。
  ros2 launch hps_bringup launch_hps.launch.py use_gui:=${use_gui}
}

main "$@"
