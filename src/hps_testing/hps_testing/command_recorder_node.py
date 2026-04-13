import csv
from datetime import datetime
from pathlib import Path
from typing import Optional

import rclpy
from autoware_msgs.msg import Command
from rclpy.node import Node


class CommandRecorderNode(Node):
    def __init__(self) -> None:
        super().__init__('command_recorder_node')

        self.declare_parameter('subscribe_topic', '/command')
        self.declare_parameter('output_file', '')
        self.declare_parameter('output_dir', './recorded_traces')
        self.declare_parameter('output_name', '')
        self.declare_parameter('overwrite', False)
        self.declare_parameter('flush_every_message', True)

        self.subscribe_topic = self.get_parameter('subscribe_topic').get_parameter_value().string_value
        output_file = self.get_parameter('output_file').get_parameter_value().string_value.strip()
        output_dir = self.get_parameter('output_dir').get_parameter_value().string_value.strip()
        output_name = self.get_parameter('output_name').get_parameter_value().string_value.strip()
        self.overwrite = self.get_parameter('overwrite').get_parameter_value().bool_value
        self.flush_every_message = self.get_parameter('flush_every_message').get_parameter_value().bool_value

        self.output_path = self._resolve_output_path(output_file, output_dir, output_name)
        self._trace_file_handle: Optional[object] = None
        self._writer: Optional[csv.writer] = None
        self._first_stamp_sec: Optional[float] = None
        self._message_count = 0

        self._open_output_file()

        self.subscription = self.create_subscription(
            Command,
            self.subscribe_topic,
            self._on_command,
            10,
        )

        self.get_logger().info(
            f'Recording {self.subscribe_topic} to {self.output_path}'
        )

    def _resolve_output_path(self, output_file: str, output_dir: str, output_name: str) -> Path:
        if output_file:
            return Path(output_file).expanduser().resolve()

        file_name = output_name
        if not file_name:
            timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
            file_name = f'command_trace_{timestamp}.csv'
        elif not file_name.endswith('.csv'):
            file_name = f'{file_name}.csv'

        base_dir = Path(output_dir).expanduser().resolve()
        return base_dir / file_name

    def _open_output_file(self) -> None:
        self.output_path.parent.mkdir(parents=True, exist_ok=True)

        if self.output_path.exists() and not self.overwrite:
            raise FileExistsError(
                f'Output file already exists: {self.output_path}. '
                f'Set overwrite:=true or choose a different output name.'
            )

        self._trace_file_handle = self.output_path.open('w', newline='')
        self._writer = csv.writer(self._trace_file_handle)
        self._writer.writerow(['t', 'speed', 'steering', 'dv_state'])
        self._trace_file_handle.flush()

    def _on_command(self, msg: Command) -> None:
        now_sec = self.get_clock().now().nanoseconds / 1e9
        if self._first_stamp_sec is None:
            self._first_stamp_sec = now_sec

        relative_time = now_sec - self._first_stamp_sec
        assert self._writer is not None
        self._writer.writerow([
            f'{relative_time:.6f}',
            f'{msg.speed:.10g}',
            f'{msg.angle:.10g}',
            int(msg.dv_state),
        ])

        self._message_count += 1
        if self.flush_every_message and self._trace_file_handle is not None:
            self._trace_file_handle.flush()

    def destroy_node(self) -> bool:
        if self._trace_file_handle is not None:
            self._trace_file_handle.flush()
            self._trace_file_handle.close()
            self._trace_file_handle = None

        self.get_logger().info(
            f'Command recorder stopped. Wrote {self._message_count} messages to {self.output_path}'
        )
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = CommandRecorderNode()
        rclpy.spin(node)
    except Exception as exc:
        if rclpy.ok():
            if node is None:
                temp_node = rclpy.create_node('command_recorder_node_error')
                temp_node.get_logger().error(str(exc))
                temp_node.destroy_node()
            else:
                node.get_logger().error(str(exc))
        raise
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
