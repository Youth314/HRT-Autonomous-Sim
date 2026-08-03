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
  # 高分屏（X11 上报高 DPI，如本机 240dpi）下 Qt 默认不自动缩放，导致字体巨大、
  # 控件却很小、整体观感奇怪。开启自动缩放，让 Qt 按屏幕 DPI 计算 DPR
  # （本机 DPR=3），字体归一、控件与字体一致缩放。
  # 如需在此基础上再整体放大，用 HPS_UI_SCALE（会与自动 DPR 相乘，如
  # HPS_UI_SCALE=1.25 → DPR≈3.75）。不要用 QSS 逐个 px 硬调控件尺寸。
  export QT_AUTO_SCREEN_SCALE_FACTOR=1
  if [ -n "${HPS_UI_SCALE:-}" ]; then
    export QT_SCALE_FACTOR="${HPS_UI_SCALE}"
  fi
  # 真正的启动逻辑仍交给 ROS launch 文件，脚本层只负责参数透传。
  ros2 launch hps_bringup launch_hps.launch.py use_gui:=${use_gui}
}

main "$@"
