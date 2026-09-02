#!/bin/bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/../common.sh"

# 全量构建的包清单
FULL_PACKAGES=(has_bringup has_core has_description has_gazebo has_msgs has_rqt_launch has_rqt_control has_testing)
# 需要在 colcon 构建前先由 ui2py 再生 UI 代码（resource/*.ui -> ui/*_ui.py）的包
UI_PACKAGE=has_rqt_launch

main() {
  has_init_default_env
  has_source_ros_base
  has_require_command python3
  has_require_command colcon

  cd "${HAS_WS_PATH}"

  # 位置参数作为包名列表；不带参数 = 全量构建。
  local packages=("$@")

  if [ "${#packages[@]}" -eq 0 ]; then
    has_log "workspace: ${HAS_WS_PATH}"
    # 赛道 JSON 是唯一信源（xacro 直接解析，无 YAML 中间层），
    # 构建前先做 schema + 语义校验，任一错误即终止构建（仅全量构建执行）。
    has_log "validating track JSON files"
    python3 src/tools/track/validate_tracks.py
    # 车辆局部坐标系唯一真源（racecar.yaml geometry/sensors）结构校验，
    # 并确保感知层未残留挂载副本（见 .agents/docs/design/coordinate-system.md）。
    has_log "validating racecar.yaml vehicle coordinate config"
    python3 src/tools/vehicle/validate_vehicle_config.py
    packages=("${FULL_PACKAGES[@]}")
  fi

  # 本次构建若包含 UI 包，先再生其 UI 代码，失败即中止（ui2py 返回非零）。
  for pkg in "${packages[@]}"; do
    if [ "${pkg}" = "${UI_PACKAGE}" ]; then
      ui2py="src/has/has_rqt/${pkg}/${pkg}/tools/ui2py.py"
      if [ -f "${ui2py}" ]; then
        has_log "generating UI code for ${pkg}"
        python3 "${ui2py}"
      fi
      break
    fi
  done

  has_log "running colcon build: ${packages[*]}"
  colcon build --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON --symlink-install \
    --packages-select "${packages[@]}"
}

main "$@"
