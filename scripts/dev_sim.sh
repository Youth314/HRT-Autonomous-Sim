#!/bin/bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/common.sh"

# 优雅停止后等待根进程退出的最大秒数（可用环境变量覆盖）。
STOP_TIMEOUT_S="${STOP_TIMEOUT_S:-30}"

usage() {
  cat <<'EOF'
用法: dev_sim.sh <start|stop|status|help>

  start [--config-dir DIR] [--log-file FILE]
       以 use_gui:=false（无头）后台启动仿真，记录根 PID 到 pidfile。
       --config-dir  指定 HAS_CONFIG_DIR（需含 launch.yaml）；缺省用当前环境值
       --log-file    日志文件；缺省 $HAS_LOG_DIR/terminal_logs/terminal_<ts>.log
  stop
       通过 gz /server_control 服务优雅停止（GUI 插件 StopSim 同款机制），
       等待根进程退出，超时后兜底杀掉进程组。
  status  查看仿真根进程是否存活
  help    本帮助
EOF
}

pidfile_path() {
  echo "${HAS_LOG_DIR}/dev_sim.pid"
}

is_alive() {
  local pid="$1"
  [[ -n "${pid}" ]] && kill -0 "${pid}" 2>/dev/null
}

# 递归收集指定进程的所有后代 PID（含 gz server 等可能脱离启动进程组的进程）。
collect_tree() {
  local parent="$1"
  local children
  children="$(pgrep -P "${parent}" 2>/dev/null || true)"
  local c
  for c in ${children}; do
    echo "${c}"
    collect_tree "${c}"
  done
}

cmd_start() {
  local config_dir="${HAS_CONFIG_DIR:-}"
  local log_file=""

  while [[ $# -gt 0 ]]; do
    case "$1" in
      --config-dir) config_dir="${2:?}"; shift 2 ;;
      --log-file)   log_file="${2:?}";   shift 2 ;;
      *) has_error "unknown option: $1"; return 1 ;;
    esac
  done

  has_init_default_env
  has_source_ros_base
  has_source_workspace_if_available
  has_require_command ros2

  if [[ -n "${config_dir}" ]]; then
    export HAS_CONFIG_DIR="${config_dir}"
  fi
  local launch_yaml="${HAS_CONFIG_DIR}/launch.yaml"
  if [[ ! -f "${launch_yaml}" ]]; then
    has_error "launch.yaml 不存在: ${launch_yaml}（用 --config-dir 指定，或先创建）"
    return 1
  fi

  local pidfile; pidfile="$(pidfile_path)"
  if [[ -f "${pidfile}" ]] && is_alive "$(cat "${pidfile}")"; then
    has_log "仿真已在运行（PID $(cat "${pidfile}")），请先 stop。"
    return 1
  fi

  mkdir -p "${HAS_LOG_DIR}/terminal_logs"
  if [[ -z "${log_file}" ]]; then
    log_file="${HAS_LOG_DIR}/terminal_logs/terminal_$(date +%Y%m%d_%H%M%S).log"
  fi

  # 独立会话（setsid）后台启动：根进程即新会话组长，stop 可按 -PID 杀整个进程组；
  # 终端输出重定向落盘（terminal_log_output 仅 GUI 路径生效，无头必须外部捕获）。
  setsid bash -c 'cd "${HAS_WS_PATH}" && exec ros2 launch has_bringup launch_has.launch.py use_gui:=false' \
    >> "${log_file}" 2>&1 &
  local pid=$!
  echo "${pid}" > "${pidfile}"
  has_log "仿真已启动（PID ${pid}，日志: ${log_file}，配置: ${HAS_CONFIG_DIR}）。"
  sleep 3
  cmd_status
}

cmd_stop() {
  has_init_default_env
  local pidfile; pidfile="$(pidfile_path)"
  if [[ ! -f "${pidfile}" ]] || ! is_alive "$(cat "${pidfile}")"; then
    has_log "仿真未在运行，无需停止。"
    rm -f "${pidfile}"
    return 0
  fi
  local pid; pid="$(cat "${pidfile}")"
  # 停止前记录整棵进程树，供兜底清理（gz server 可能脱离启动进程组，进程组杀不死）。
  local descendants
  descendants="$(collect_tree "${pid}" || true)"

  # 优雅停止：请求 gz 的 /server_control 服务（按分区路由，只作用于本 sim 的 gz-server）。
  # gz-server 退出 → on_exit_shutdown 触发 → launch 树连带关闭各节点。
  # 命令族按 ROS_DISTRO：Humble=ign/ignition.msgs，Jazzy=gz/gz.msgs（Harmonic 无 ign）。
  local gz_bin="ign" gz_ns="ignition.msgs"
  if [[ "${ROS_DISTRO:-}" == "jazzy" ]]; then gz_bin="gz"; gz_ns="gz.msgs"; fi
  if has_require_command "${gz_bin}"; then
    if "${gz_bin}" service -s /server_control --reqtype "${gz_ns}.ServerControl" \
      --reptype "${gz_ns}.Boolean" --timeout 1000 -r 'stop: 1' >/dev/null 2>&1; then
      has_log "已请求 gz-server 优雅停止。"
    else
      has_error "调用 /server_control 失败，将直接杀进程组兜底。"
    fi
  fi

  local waited=0
  while (( waited < STOP_TIMEOUT_S )); do
    if ! is_alive "${pid}"; then
      rm -f "${pidfile}"
      has_log "仿真已退出（PID ${pid}，耗时 ${waited}s）。"
      return 0
    fi
    sleep 1
    (( waited += 1 ))
  done

  has_error "等待超时（${STOP_TIMEOUT_S}s），兜底杀掉进程组 -${pid}。"
  kill -- "-${pid}" 2>/dev/null || true
  sleep 3
  if is_alive "${pid}"; then
    has_error "进程组未退出，强制 kill -9。"
    kill -9 -- "-${pid}" 2>/dev/null || true
  fi

  # 残留后代兜底清理（如 gz server）：SIGTERM 优先，随后 SIGKILL。
  local d
  for d in ${descendants}; do
    if is_alive "${d}"; then
      kill "${d}" 2>/dev/null || true
    fi
  done
  sleep 3
  for d in ${descendants}; do
    if is_alive "${d}"; then
      kill -9 "${d}" 2>/dev/null || true
    fi
  done

  rm -f "${pidfile}"
  has_log "仿真已停止。"
}

cmd_status() {
  has_init_default_env
  local pidfile; pidfile="$(pidfile_path)"
  if [[ -f "${pidfile}" ]] && is_alive "$(cat "${pidfile}")"; then
    has_log "运行中（PID $(cat "${pidfile}")）。"
  else
    rm -f "${pidfile}"
    has_log "未在运行。"
  fi
}

main() {
  local cmd="${1:-help}"
  case "${cmd}" in
    start) shift; cmd_start "$@" ;;
    stop)  cmd_stop ;;
    status) cmd_status ;;
    help|--help|-h) usage ;;
    *) has_error "unknown command: ${cmd}"; usage; return 1 ;;
  esac
}

main "$@"
