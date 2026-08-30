#!/bin/bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/common.sh"

usage() {
  cat <<'EOF'
Usage:
  has run
  has run --gui true
  has run --gui false
  has build                     # 全量构建（校验 track JSON + 再生 rqt UI + colcon build）
  has build [PACKAGE...]        # 只构建指定包（如 has build has_rqt_launch）
  has clean
EOF
}

main() {
  has_init_default_env

  if [ "$#" -eq 0 ]; then
    bash "${SCRIPT_DIR}/tasks/run.sh"
    return 0
  fi

  # 这里只做命令分发，不在这一层叠加业务逻辑，避免入口不断变胖。
  case "$1" in
    run)
      shift
      bash "${SCRIPT_DIR}/tasks/run.sh" "$@"
      ;;
    build)
      shift
      bash "${SCRIPT_DIR}/tasks/build.sh" "$@"
      ;;
    clean)
      shift
      bash "${SCRIPT_DIR}/tasks/clean.sh" "$@"
      ;;
    help|-h|--help)
      usage
      ;;
    *)
      has_error "unknown command: $1"
      usage
      return 1
      ;;
  esac
}

main "$@"
