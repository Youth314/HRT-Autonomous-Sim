import os
import struct
import termios
from pathlib import Path
from typing import Dict, List

import rclpy
from autoware_msgs.msg import Command
from rclpy.node import Node


TIMER_PERIOD_MS = 20.0

MAX_FORWARD_VEL = 20.0
MAX_REVERSE_VEL = -5.0
ACCEL = 8.0
BRAKE_DECEL = 20.0
REVERSE_ACCEL = 4.0
COAST_DECEL = 8.0
ESTOP_DECEL = 40.0

MAX_STEERING = 30.0
STEER_RATE = 20.0
STEER_RETURN_RATE = 15.0

EV_KEY = 0x01
KEY_Q = 16
KEY_W = 17
KEY_A = 30
KEY_S = 31
KEY_D = 32
KEY_SPACE = 57

INPUT_EVENT_STRUCT = struct.Struct('llHHi')


class KeyboardControlNode(Node):
    def __init__(self) -> None:
        super().__init__('keyboard_control_node')

        self.publisher = self.create_publisher(Command, '/command', 10)

        self.evdev_fds: List[int] = self._open_all_keyboards()
        if not self.evdev_fds:
            self.get_logger().fatal(
                'Cannot open any keyboard evdev device. '
                'Please run: sudo usermod -aG input $USER (then re-login).'
            )
            raise RuntimeError('No keyboard evdev device available.')

        self._tty_fd = None
        self._old_termios = None
        self._terminal_configured = False
        self._configure_terminal()

        self.key_w_pressed = False
        self.key_s_pressed = False
        self.key_a_pressed = False
        self.key_d_pressed = False
        self.emergency_stop = False
        self.exit_requested = False

        self.velocity = 0.0
        self.steer_angle = 0.0

        self.create_timer(TIMER_PERIOD_MS / 1000.0, self._on_timer)

        self.get_logger().info('=== Keyboard Racing Control (evdev) ===')
        self.get_logger().info('W: accelerate  S: brake/reverse')
        self.get_logger().info('A: steer left  D: steer right')
        self.get_logger().info('Space: emergency stop  Q: quit')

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

    def _configure_terminal(self) -> None:
        # ros2 launch may provide a non-TTY stdin, but the process can still
        # have a controlling terminal. Try /dev/tty first, fallback to stdin.
        candidate_fd = None
        try:
            candidate_fd = os.open('/dev/tty', os.O_RDWR)
        except OSError:
            if os.isatty(0):
                candidate_fd = 0

        if candidate_fd is None:
            self.get_logger().info('No TTY available, skipping terminal mode configuration.')
            return

        self._old_termios = termios.tcgetattr(candidate_fd)
        new_attrs = termios.tcgetattr(candidate_fd)
        new_attrs[3] &= ~(termios.ICANON | termios.ECHO)
        termios.tcsetattr(candidate_fd, termios.TCSANOW, new_attrs)
        self._tty_fd = candidate_fd
        self._terminal_configured = True

    def _restore_terminal(self) -> None:
        if not self._terminal_configured or self._old_termios is None or self._tty_fd is None:
            return

        termios.tcflush(self._tty_fd, termios.TCIFLUSH)
        termios.tcsetattr(self._tty_fd, termios.TCSANOW, self._old_termios)

        if self._tty_fd != 0:
            try:
                os.close(self._tty_fd)
            except OSError:
                pass

        self._tty_fd = None

    def _on_timer(self) -> None:
        dt = TIMER_PERIOD_MS / 1000.0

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
                if code == KEY_W:
                    self.key_w_pressed = pressed
                elif code == KEY_S:
                    self.key_s_pressed = pressed
                elif code == KEY_A:
                    self.key_a_pressed = pressed
                elif code == KEY_D:
                    self.key_d_pressed = pressed
                elif code == KEY_SPACE and pressed:
                    self.emergency_stop = True
                    self.key_w_pressed = False
                    self.key_s_pressed = False
                    self.key_a_pressed = False
                    self.key_d_pressed = False
                elif code == KEY_Q and pressed:
                    self.get_logger().info('Quit.')
                    self.exit_requested = True
                    return

        if self.key_w_pressed or self.key_s_pressed:
            self.emergency_stop = False

        self._update_velocity(dt)
        self._update_steering(dt)

        msg = Command()
        msg.speed = float(self.velocity)
        msg.angle = float(self.steer_angle)
        self.publisher.publish(msg)

    def _update_velocity(self, dt: float) -> None:
        accel = self.key_w_pressed and not self.key_s_pressed
        brake = self.key_s_pressed and not self.key_w_pressed

        if self.emergency_stop:
            self.velocity = self._move_toward(self.velocity, 0.0, ESTOP_DECEL * dt)
        elif accel:
            self.velocity += ACCEL * dt
        elif brake:
            if self.velocity > 0.01:
                self.velocity -= BRAKE_DECEL * dt
            else:
                self.velocity -= REVERSE_ACCEL * dt
        else:
            self.velocity = self._move_toward(self.velocity, 0.0, COAST_DECEL * dt)

        self.velocity = max(min(self.velocity, MAX_FORWARD_VEL), MAX_REVERSE_VEL)

    def _update_steering(self, dt: float) -> None:
        left = self.key_a_pressed and not self.key_d_pressed
        right = self.key_d_pressed and not self.key_a_pressed

        if left:
            self.steer_angle += STEER_RATE * dt
        elif right:
            self.steer_angle -= STEER_RATE * dt
        else:
            self.steer_angle = self._move_toward(self.steer_angle, 0.0, STEER_RETURN_RATE * dt)

        self.steer_angle = max(min(self.steer_angle, MAX_STEERING), -MAX_STEERING)

    @staticmethod
    def _move_toward(value: float, target: float, step: float) -> float:
        if value < target:
            return min(value + step, target)
        if value > target:
            return max(value - step, target)
        return target

    def destroy_node(self) -> bool:
        for fd in self.evdev_fds:
            try:
                os.close(fd)
            except OSError:
                pass

        try:
            self._restore_terminal()
        except Exception:
            pass

        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = KeyboardControlNode()
        while rclpy.ok() and not node.exit_requested:
            rclpy.spin_once(node, timeout_sec=0.1)
    except Exception as exc:
        if rclpy.ok():
            if node is None:
                temp_node = rclpy.create_node('keyboard_control_node_error')
                temp_node.get_logger().error(str(exc))
                temp_node.destroy_node()
            else:
                node.get_logger().error(str(exc))
        raise
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
