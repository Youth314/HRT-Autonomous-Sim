import math
import os
import random
import struct
from pathlib import Path
from typing import Dict, List

import rclpy
from geometry_msgs.msg import Pose
from rclpy.node import Node


EV_KEY = 0x01
KEY_Q = 16
KEY_SPACE = 57

INPUT_EVENT_STRUCT = struct.Struct('llHHi')


class RandomTeleportNode(Node):
    def __init__(self) -> None:
        super().__init__('random_teleport_node')

        self.pose_publisher = self.create_publisher(Pose, '/core/set_pose', 10)

        self.evdev_fds: List[int] = self._open_all_keyboards()
        if not self.evdev_fds:
            self.get_logger().fatal(
                'Cannot open any keyboard evdev device. '
                'Please run: sudo usermod -aG input $USER (then re-login).'
            )
            raise RuntimeError('No keyboard evdev device available.')

        self.exit_requested = False
        self.create_timer(0.02, self._on_timer)

        self.get_logger().info('=== Random Teleport Node (evdev) ===')
        self.get_logger().info('Press Space to teleport racecar to random x/y in [-10, 10] and random yaw.')
        self.get_logger().info('Press Q to quit.')

    def _parse_input_devices(self) -> Dict[int, str]:
        event_to_name: Dict[int, str] = {}
        proc_file = Path('/proc/bus/input/devices')
        if not proc_file.exists():
            return event_to_name

        blocks = proc_file.read_text(encoding='utf-8', errors='ignore').split('\n\n')
        for block in blocks:
            lines = [line.strip() for line in block.splitlines() if line.strip()]
            if not lines:
                continue

            handlers_line = next((line for line in lines if line.startswith('H: ')), '')
            if 'kbd' not in handlers_line:
                continue

            name_line = next((line for line in lines if line.startswith('N: Name=')), '')
            device_name = name_line.split('=', 1)[1].strip('"') if '=' in name_line else 'unknown'

            for token in handlers_line.split():
                if token.startswith('event'):
                    index_text = token[len('event'):]
                    if index_text.isdigit():
                        event_to_name[int(index_text)] = device_name

        return event_to_name

    def _open_all_keyboards(self) -> List[int]:
        self.get_logger().info('Scanning /dev/input/event* for keyboards ...')
        keyboard_map = self._parse_input_devices()
        fds: List[int] = []

        for index in sorted(keyboard_map.keys()):
            path = f'/dev/input/event{index}'
            try:
                fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
            except OSError:
                continue
            fds.append(fd)
            self.get_logger().info(f'Using {path}: {keyboard_map[index]}')

        self.get_logger().info(f'Listening on {len(fds)} keyboard device(s).')
        return fds

    def _on_timer(self) -> None:
        for fd in self.evdev_fds:
            while True:
                try:
                    data = os.read(fd, INPUT_EVENT_STRUCT.size)
                except BlockingIOError:
                    break
                except OSError:
                    break

                if len(data) != INPUT_EVENT_STRUCT.size:
                    break

                _, _, event_type, code, value = INPUT_EVENT_STRUCT.unpack(data)
                if event_type != EV_KEY:
                    continue
                if value == 2:
                    continue

                pressed = value == 1
                if code == KEY_Q and pressed:
                    self.get_logger().info('Quit.')
                    self.exit_requested = True
                    return

                if code == KEY_SPACE and pressed:
                    self._publish_random_pose()

    def _publish_random_pose(self) -> None:
        x = random.uniform(-10.0, 10.0)
        y = random.uniform(-10.0, 10.0)
        yaw = random.uniform(-math.pi, math.pi)

        msg = Pose()
        msg.position.x = float(x)
        msg.position.y = float(y)
        msg.position.z = 0.0

        half_yaw = yaw * 0.5
        msg.orientation.x = 0.0
        msg.orientation.y = 0.0
        msg.orientation.z = float(math.sin(half_yaw))
        msg.orientation.w = float(math.cos(half_yaw))

        self.pose_publisher.publish(msg)

        self.get_logger().info(
            f'Teleport command published: x={x:.3f}, y={y:.3f}, yaw={yaw:.3f} rad'
        )

    def destroy_node(self) -> bool:
        for fd in self.evdev_fds:
            try:
                os.close(fd)
            except OSError:
                pass

        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = RandomTeleportNode()
        while rclpy.ok() and not node.exit_requested:
            rclpy.spin_once(node, timeout_sec=0.1)
    except Exception as exc:
        if rclpy.ok():
            if node is None:
                temp_node = rclpy.create_node('random_teleport_node_error')
                temp_node.get_logger().error(str(exc))
                temp_node.destroy_node()
            else:
                node.get_logger().error(str(exc))
        raise
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
