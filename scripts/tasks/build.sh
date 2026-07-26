#!/bin/bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/../common.sh"

main() {
  hps_init_default_env
  hps_source_ros_base
  hps_require_command python3
  hps_require_command colcon

  cd "${HPS_WS_PATH}"

  hps_log "workspace: ${HPS_WS_PATH}"
  # 赛道 JSON 是唯一信源（xacro 直接解析，无 YAML 中间层），
  # 构建前先做 schema + 语义校验，任一错误即终止构建。
  hps_log "validating track JSON files"
  python3 src/tools/track/validate_tracks.py

  hps_log "running colcon build"
  colcon build --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON --symlink-install --packages-select hps_bringup hps_core hps_description hps_gazebo hps_msgs hps_rqt_launch hps_rqt_control hps_testing
}

main "$@"
