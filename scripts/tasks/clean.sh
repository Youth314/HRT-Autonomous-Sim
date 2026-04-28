#!/bin/bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/../common.sh"

main() {
  hps_init_default_env
  cd "${HPS_WS_PATH}"

  # 自动收集 src/hps 下的 ROS 包，避免每次增删包都要手改清单。
  mapfile -t HPS_PACKAGES < <(
    find src/hps -name package.xml -print0 2>/dev/null \
      | while IFS= read -r -d '' package_xml; do
          sed -n 's:.*<name>\([^<]*\)</name>.*:\1:p' "${package_xml}" | head -n 1
        done \
      | awk 'NF' \
      | sort -u
  )

  hps_log "workspace: ${HPS_WS_PATH}"

  if [ "${#HPS_PACKAGES[@]}" -eq 0 ]; then
    hps_log "no HPS packages found under src/hps"
  else
    hps_log "packages to clean: ${HPS_PACKAGES[*]}"
  fi

  if [ -d log ] || [ -L log ]; then
    hps_log "removing log"
    rm -rf log
  fi

  # 只清理 HPS 自己的包产物，避免误删同工作空间中的其他包。
  for package_name in "${HPS_PACKAGES[@]}"; do
    for base_dir in build install; do
      target_path="${base_dir}/${package_name}"
      if [ -e "${target_path}" ] || [ -L "${target_path}" ]; then
        hps_log "removing ${target_path}"
        rm -rf "${target_path}"
      fi
    done
  done

  hps_log "clean complete"
}

main "$@"
