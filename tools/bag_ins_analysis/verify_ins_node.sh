#!/usr/bin/env bash
# 单节点验证脚本：mock_odom_pub + ins_output_pub_node + 录制 /INSOutput（无需 Gazebo）。
#
# 用途：在无 Gazebo（或沙箱/CI 无法跑 gz）的环境下，对 ins_output_pub_node 的
# 噪声/量化/时序输出做端到端验证：mock 提供脚本化 /sim/odom 轨迹（静止→匀速→转弯→
# 停车），录制 60s /INSOutput 后用 extract_ins.py + analyze_ins.py 分析对比实车特征。
# 注意：全部进程须在同一命令实例（沙箱按实例隔离 DDS 共享内存）。
#
# 用法（工作区根目录）：
#   source scripts/setup.sh
#   bash tools/bag_ins_analysis/verify_ins_node.sh [录制秒数]
#
# 产物：
#   ${HPS_WS_PATH}/.sim_log/verify/records/sim_run/bag/   （rosbag2，供 extract_ins.py）
set -u

WS="${HPS_WS_PATH:?需要 HPS_WS_PATH（source scripts/setup.sh）}"
DURATION_S="${1:-60}"
REC_BAG="${WS}/.sim_log/verify/records/sim_run/bag"
export ROS_LOG_DIR="${WS}/.sim_log/ros_log"
mkdir -p "${ROS_LOG_DIR}"
source "${WS}/scripts/setup.sh"

rm -rf "${REC_BAG}"
echo "[verify] 启动 mock odom（100Hz）+ ins_output_pub_node…"
python3 "${WS}/tools/bag_ins_analysis/mock_odom_pub.py" > "${WS}/.sim_log/verify/mock.log" 2>&1 &
MOCK_PID=$!
ros2 run hps_core ins_output_pub_node --ros-args -p publish_rate:=100 \
    > "${WS}/.sim_log/verify/ins_node.log" 2>&1 &
INS_PID=$!

cleanup() {
    kill "${INS_PID}" "${MOCK_PID}" 2>/dev/null || true
    wait 2>/dev/null || true
}
trap cleanup EXIT
# 跳过启动期 fault_injection 窗口（stutter/anomaly 在 0~1s）
sleep 3

echo "[verify] 录制 ${DURATION_S}s…"
timeout "${DURATION_S}" ros2 bag record /INSOutput -o "${REC_BAG}" \
    > "${WS}/.sim_log/verify/record.log" 2>&1
echo "[verify] 录制完成："
ls -la "${REC_BAG}" 2>/dev/null