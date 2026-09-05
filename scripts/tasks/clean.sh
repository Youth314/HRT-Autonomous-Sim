#!/bin/bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/../common.sh"

main() {
  has_init_default_env
  cd "${HAS_WS_PATH}"

  # 自动收集 src/has 下的 ROS 包，避免每次增删包都要手改清单。
  mapfile -t HAS_PACKAGES < <(
    find src/has -name package.xml -print0 2>/dev/null \
      | while IFS= read -r -d '' package_xml; do
          sed -n 's:.*<name>\([^<]*\)</name>.*:\1:p' "${package_xml}" | head -n 1
        done \
      | awk 'NF' \
      | sort -u
  )

  has_log "workspace: ${HAS_WS_PATH}"

  if [ "${#HAS_PACKAGES[@]}" -eq 0 ]; then
    has_log "no HAS packages found under src/has"
  else
    has_log "packages to clean: ${HAS_PACKAGES[*]}"
  fi

  if [ -d log ] || [ -L log ]; then
    has_log "removing log"
    rm -rf log
  fi

  # rqt / Qt 运行时状态缓存（rqt 的 XDG_CONFIG_HOME 由 launch 仅对 rqt
  # 进程注入到仓库内，见 has_bringup/launch/launch_has.launch.py）：
  # 缓存会绕过插件环境扫描，删包/改名后残留的 plugin.xml 路径会让 rqt
  # 每次启动报 "plugin.xml not found"，且重编译/重建环境都无法消除。
  # 删除后 rqt 下次启动自动重新爬取插件（仅损失界面布局记忆，无害）。
  rqt_cache_path="${HAS_WS_PATH}/.config/rqt/ros.org"
  if [ -e "${rqt_cache_path}" ]; then
    has_log "removing rqt/Qt runtime state cache: ${rqt_cache_path}"
    rm -rf "${rqt_cache_path}"
  fi

  # 只清理 HAS 自己的包产物，避免误删同工作空间中的其他包。
  for package_name in "${HAS_PACKAGES[@]}"; do
    for base_dir in build install; do
      target_path="${base_dir}/${package_name}"
      if [ -e "${target_path}" ] || [ -L "${target_path}" ]; then
        has_log "removing ${target_path}"
        rm -rf "${target_path}"
      fi
    done
  done

  has_log "clean complete"
}

main "$@"
