#!/usr/bin/env python3
"""模拟 /sim/odom 源（100Hz），供 ins_output_pub_node 单节点验证（无需 Gazebo）。

轨迹（总长 ~60s，world 系 x=北，yaw 逆时针为正）：
  0~8s     静止
  8~10s    直线加速至 8 m/s（4 m/s²）
  10~30s   匀速 8 m/s
  30~36s   左转（yaw rate 30°/s，车速 8 m/s → 半径 ~15.3m）
  36~46s   匀速 8 m/s
  46~50s   减速至 0（2 m/s²）
  50~60s   静止
"""

import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry

RATE = 100.0
DT = 1.0 / RATE


def target_state(t):
    """返回 (vx_world, yaw_rate_radps)：目标车速与转向角速度。"""
    if t < 8.0:
        return 0.0, 0.0
    if t < 10.0:
        return 4.0 * (t - 8.0), 0.0
    if t < 30.0:
        return 8.0, 0.0
    if t < 36.0:
        return 8.0, 30.0 * math.pi / 180.0
    if t < 46.0:
        return 8.0, 0.0
    if t < 50.0:
        return 8.0 * (50.0 - t) / 4.0, 0.0
    return 0.0, 0.0


class MockOdomNode(Node):
    def __init__(self):
        super().__init__('mock_odom_pub')
        self.pub = self.create_publisher(Odometry, '/sim/odom', 10)
        self.timer = self.create_timer(DT, self.tick)
        self.t = 0.0
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

    def tick(self):
        vx, yaw_rate = target_state(self.t)
        self.yaw += yaw_rate * DT
        self.x += vx * math.cos(self.yaw) * DT
        self.y += vx * math.sin(self.yaw) * DT
        self.t += DT

        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(self.yaw / 2.0)
        msg.twist.twist.linear.x = vx
        msg.twist.twist.linear.y = 0.0
        msg.twist.twist.linear.z = 0.0
        msg.twist.twist.angular.z = yaw_rate
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = MockOdomNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()