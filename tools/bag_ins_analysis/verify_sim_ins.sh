#!/usr/bin/env bash
# headless 验证脚本：启动 hps 仿真 → 就绪探测 → 录制 /INSOutput → 优雅停止。
#
# 注意：本脚本的"仿真 + 探测 + 录制"必须运行在同一个进程/沙箱上下文内
# （沙箱按命令实例隔离 /dev/shm 与 /tmp，跨实例的 DDS 传输不可靠）。
#
# 用法（在工作区根目录）：
#   source scripts/setup.sh
#   HPS_CONFIG_DIR=<含 launch.yaml 的配置目录> bash tools/bag_ins_analysis/verify_sim_ins.sh [录制秒数]
#
# 产物：
#   ${HPS_WS_PATH}/.sim_log/verify/records/sim_run/bag/   （rosbag2，供 extract_ins.py 分析）
#   ${HPS_WS_PATH}/.sim_log/verify/verify_run.log         （仿真日志）
#   ${HPS_WS_PATH}/.sim_log/verify/record.log             （录制日志）
set -u

WS="${HPS_WS_PATH:?需要 HPS_WS_PATH（source scripts/setup.sh）}"
CFG_DIR="${HPS_CONFIG_DIR:?需要 HPS_CONFIG_DIR}"
DURATION_S="${1:-75}"
REC_DIR="${WS}/.sim_log/verify/records"
export ROS_LOG_DIR="${WS}/.sim_log/ros_log"
unset DISPLAY # 无显示器环境：launch 会附加 --headless-rendering（EGL）
mkdir -p "${ROS_LOG_DIR}" "${REC_DIR}/sim_run"

echo "[verify] 启动仿真（headless, cfg=${CFG_DIR}）"
source "${WS}/scripts/setup.sh"
hps run --gui false > "${WS}/.sim_log/verify/verify_run.log" 2>&1 &
HPS_PID=$!

cleanup() {
    echo "[verify] 停止仿真（ign server_control 优雅退出）"
    ign service -s /server_control --reqtype ignition.msgs.ServerControl \
        --reptype ignition.msgs.Boolean --timeout 1000 -r 'stop: 1' >/dev/null 2>&1 \
        || echo "[verify] ign 优雅退出失败，将 SIGTERM hps 进程"
    for _ in $(seq 1 30); do
        kill -0 "${HPS_PID}" 2>/dev/null || break
        sleep 1
    done
    kill -TERM "${HPS_PID}" 2>/dev/null || true
}
trap cleanup EXIT

echo "[verify] 等待 /INSOutput 就绪（最多 300s）…"
ready=0
for _ in $(seq 1 30); do
    if timeout 5 ros2 topic hz /INSOutput --window 5 >/dev/null 2>&1; then
        echo "[verify] /INSOutput 就绪"
        ready=1
        break
    fi
    sleep 10
done
if [ "${ready}" -ne 1 ]; then
    echo "[verify] 超时未就绪，见 verify_run.log 尾部："
    tail -20 "${WS}/.sim_log/verify/verify_run.log"
    exit 1
fi

echo "[verify] 录制 ${DURATION_S}s…"
rm -rf "${REC_DIR}/sim_run/bag"
timeout "${DURATION_S}" ros2 bag record /INSOutput \
    -o "${REC_DIR}/sim_run/bag" > "${WS}/.sim_log/verify/record.log" 2>&1
echo "[verify] 录制完成："
ls -la "${REC_DIR}/sim_run/bag/" 2>/dev/null