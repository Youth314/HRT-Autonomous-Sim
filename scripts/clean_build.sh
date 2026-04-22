#!/bin/bash
set -euo pipefail

# 获取当前脚本所在目录
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# workspace 根目录
WS_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

cd "${WS_ROOT}"

# 自动收集 src/hps 下的所有 ROS 2 包名，避免手动维护清单
mapfile -t HPS_PACKAGES < <(
  find src/hps -name package.xml -print0 2>/dev/null \
    | while IFS= read -r -d '' package_xml; do
        sed -n 's:.*<name>\([^<]*\)</name>.*:\1:p' "${package_xml}" | head -n 1
      done \
    | awk 'NF' \
    | sort -u
)

echo "[HPS] workspace: ${WS_ROOT}"

if [ "${#HPS_PACKAGES[@]}" -eq 0 ]; then
  echo "[HPS] no HPS packages found under src/hps"
else
  echo "[HPS] packages to clean: ${HPS_PACKAGES[*]}"
fi

if [ -d log ] || [ -L log ]; then
  echo "[HPS] removing log"
  rm -rf log
fi

for package_name in "${HPS_PACKAGES[@]}"; do
  for base_dir in build install; do
    target_path="${base_dir}/${package_name}"
    if [ -e "${target_path}" ] || [ -L "${target_path}" ]; then
      echo "[HPS] removing ${target_path}"
      rm -rf "${target_path}"
    fi
  done
done

echo "[HPS] clean complete"
