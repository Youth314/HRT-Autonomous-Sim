#!/usr/bin/env python3
"""验证"延迟话题"的 sim 时间戳年龄（数据年龄），配合统一延迟机制使用。

语义：delay = 送达时参考 sim 时间 − 消息 header.stamp。
以参考话题（默认 /sim/odom）的最新 sim 时间戳近似"当前 sim 时间"，
收集 N 条延迟话题消息的 age 后断言 mean 落在 [expected-ms ± tolerance-ms]。

示例：
  python3 scripts/verify_topic_delay.py --delayed /current_pose --ref /sim/odom \
      --expected-ms 200 --tolerance-ms 250 --samples 50
  python3 scripts/verify_topic_delay.py --delay-zero --delayed /lidar_output --ref /sim/odom
"""
import argparse
import importlib
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy

# 话题 -> 消息类型（脚本需知道被订阅话题的具体类型；未知话题直接报错）。
TOPIC_TYPES = {
    '/current_pose': 'geometry_msgs/msg/PoseStamped',
    '/INSOutput': 'ins_msgs/msg/INSOutput',
    '/lidar_output': 'lidar_msgs/msg/LidarOutput',
    '/sense_cone_bbox': 'jsk_recognition_msgs/msg/BoundingBoxArray',
    '/final_waypoints': 'autoware_msgs/msg/Lane',
    '/sim/odom': 'nav_msgs/msg/Odometry',
}


def import_msg_type(msg_type):
    pkg, _, name = msg_type.split('/')
    try:
        return getattr(importlib.import_module(f'{pkg}.msg'), name)
    except (ImportError, AttributeError) as exc:
        raise SystemExit(
            f'[ERROR] 无法加载消息类型 {msg_type}（ROS 环境是否已 source？）: {exc}')


def parse_args():
    parser = argparse.ArgumentParser(description='验证延迟话题的 sim 时间戳年龄')
    parser.add_argument('--delayed', required=True,
                        help=f'被延迟话题名（需带 header.stamp），支持: {", ".join(TOPIC_TYPES)}')
    parser.add_argument('--ref', default='/sim/odom', help='参考话题（提供"当前 sim 时间"）')
    parser.add_argument('--expected-ms', type=float, default=0.0, help='期望延迟（毫秒）')
    parser.add_argument('--tolerance-ms', type=float, default=0.0,
                        help='容差（毫秒）；0 时按 2×发布周期 + 50ms 估算')
    parser.add_argument('--rate', type=float, default=10.0, help='延迟话题发布频率（Hz）')
    parser.add_argument('--samples', type=int, default=50, help='有效样本数')
    parser.add_argument('--delay-zero', action='store_true',
                        help='零延迟回归模式：断言 mean age 不超过 --zero-threshold-ms')
    parser.add_argument('--zero-threshold-ms', type=float, default=50.0, help='零延迟模式年龄上限（毫秒）')
    parser.add_argument('--timeout', type=float, default=90.0, help='整体等待超时（秒）')
    parser.add_argument('--print-samples', action='store_true', help='打印每条样本年龄')
    return parser.parse_args()


def stamp_ns(stamp):
    return stamp.sec * 1000000000 + stamp.nanosec


class DelayVerifier(Node):
    def __init__(self, args):
        super().__init__('delay_verifier')
        self.args = args
        self.latest_ref_ns = None
        self.ages_ms = []
        self.ref_drops = 0
        self.negatives = 0
        self.done = False

        # best_effort 订阅：兼容发布侧 reliable / best_effort 两种 QoS。
        profile = QoSProfile(depth=10, history=HistoryPolicy.KEEP_LAST,
                             reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(import_msg_type(TOPIC_TYPES[args.ref]), args.ref,
                                 self.on_ref, profile)
        self.create_subscription(import_msg_type(TOPIC_TYPES[args.delayed]), args.delayed,
                                 self.on_delayed, profile)

    def on_ref(self, msg):
        self.latest_ref_ns = stamp_ns(msg.header.stamp)

    def on_delayed(self, msg):
        if self.done:
            return
        if self.latest_ref_ns is None:
            self.ref_drops += 1
            return
        age_ms = (self.latest_ref_ns - stamp_ns(msg.header.stamp)) / 1e6
        if age_ms < 0:
            self.negatives += 1
            return
        self.ages_ms.append(age_ms)
        if self.args.print_samples:
            print(f'[sample] age={age_ms:.1f} ms', flush=True)
        if len(self.ages_ms) >= self.args.samples:
            self.done = True

    def report(self):
        args = self.args
        print(f'--- 话题 {args.delayed}（参考 {args.ref}）---', flush=True)
        print(f'有效样本: {len(self.ages_ms)}，参考未就绪丢弃: {self.ref_drops}，'
              f'负年龄丢弃: {self.negatives}', flush=True)
        if not self.ages_ms:
            print('RESULT: FAIL（无有效样本，检查仿真是否在跑、参考话题是否有数据）', flush=True)
            return False

        mean = sum(self.ages_ms) / len(self.ages_ms)
        print(f'age mean/min/max = {mean:.1f} / {min(self.ages_ms):.1f} / '
              f'{max(self.ages_ms):.1f} ms', flush=True)

        if args.delay_zero:
            passed = mean <= args.zero_threshold_ms
            print(f'RESULT: {"PASS" if passed else "FAIL"}（零延迟，阈值 {args.zero_threshold_ms} ms）',
                  flush=True)
            return passed

        tol = args.tolerance_ms if args.tolerance_ms > 0 else 2.0 * (1000.0 / args.rate) + 50.0
        passed = (args.expected_ms - tol) <= mean <= (args.expected_ms + tol)
        print(f'RESULT: {"PASS" if passed else "FAIL"}'
              f'（期望 {args.expected_ms} ms ± {tol:.0f} ms）', flush=True)
        return passed


def main():
    args = parse_args()
    if args.delayed not in TOPIC_TYPES:
        raise SystemExit(f'[ERROR] 未知话题 {args.delayed}，支持: {", ".join(sorted(TOPIC_TYPES))}')
    if args.ref not in TOPIC_TYPES:
        raise SystemExit(f'[ERROR] 未知参考话题 {args.ref}，支持: {", ".join(sorted(TOPIC_TYPES))}')

    rclpy.init(args=[])
    node = DelayVerifier(args)
    deadline = time.monotonic() + args.timeout
    try:
        while rclpy.ok() and not node.done and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not node.done and time.monotonic() >= deadline:
            print(f'[WARN] 等待超时（{args.timeout}s），使用已收集样本判定。', flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(0 if node.report() else 1)


if __name__ == '__main__':
    main()
