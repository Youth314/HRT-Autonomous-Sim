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
  # 高分屏（X11 上报高 DPI，如本机 240dpi）下 Qt 字体按屏幕 DPI 渲染（巨大）、
  # 控件却不缩放（很小），两者比例失衡。这里把字体与整体缩放解耦：
  #   - QT_FONT_DPI=96：把字体归一到 96dpi（正常大小），修复比例
  #   - QT_SCALE_FACTOR：单独控制整体缩放（默认 2，HPS_UI_SCALE 可覆盖，
  #     如 HPS_UI_SCALE=1.5 / 2 / 2.5 hps run 整体调大调小）
  # 不要用 QSS 逐个 px 硬调控件尺寸。
  export QT_AUTO_SCREEN_SCALE_FACTOR=0
  export QT_FONT_DPI=96
  export QT_SCALE_FACTOR="${HPS_UI_SCALE:-2}"
  # 真正的启动逻辑仍交给 ROS launch 文件，脚本层只负责参数透传。
  ros2 launch hps_bringup launch_hps.launch.py use_gui:=${use_gui}
}

main "$@"
