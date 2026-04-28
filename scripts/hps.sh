#!/bin/bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/common.sh"

usage() {
  cat <<'EOF'
Usage:
  hps run
  hps run --gui true
  hps run --gui false
  hps build
  hps clean
EOF
}

main() {
  hps_init_default_env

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
      hps_error "unknown command: $1"
      usage
      return 1
      ;;
  esac
}

main "$@"
