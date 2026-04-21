import csv
from dataclasses import dataclass
from pathlib import Path
from time import monotonic
from typing import List

import rclpy
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from autoware_msgs.msg import Command
from rclpy.node import Node


@dataclass(frozen=True)
class CommandTraceSample:
    time_from_start: float
    speed: float
    angle: float
    dv_state: int


class CommandReplayNode(Node):
    def __init__(self) -> None:
        super().__init__('command_replay_node')

        self.declare_parameter('trace_file', '')
        self.declare_parameter('trace_name', 'straight_accel')
        self.declare_parameter('publish_topic', '/command')
        self.declare_parameter('timer_period_sec', 0.01)
        self.declare_parameter('start_delay_sec', 2.0)
        self.declare_parameter('hold_last_command', True)
        self.declare_parameter('loop', False)
        self.declare_parameter('announce_each_sample', False)

        trace_file = self.get_parameter('trace_file').get_parameter_value().string_value.strip()
        trace_name = self.get_parameter('trace_name').get_parameter_value().string_value.strip()
        self.publish_topic = self.get_parameter('publish_topic').get_parameter_value().string_value
        self.timer_period_sec = self.get_parameter('timer_period_sec').get_parameter_value().double_value
        self.start_delay_sec = self.get_parameter('start_delay_sec').get_parameter_value().double_value
        self.hold_last_command = self.get_parameter('hold_last_command').get_parameter_value().bool_value
        self.loop = self.get_parameter('loop').get_parameter_value().bool_value
        self.announce_each_sample = self.get_parameter('announce_each_sample').get_parameter_value().bool_value

        self.trace_file = self._resolve_trace_file(trace_file, trace_name)
        self.samples = self._load_trace(self.trace_file)
        self.publisher = self.create_publisher(Command, self.publish_topic, 10)

        self._started = False
        self._finished = False
        self._sample_index = 0
        self._start_monotonic = monotonic() + self.start_delay_sec
        self._last_msg = Command()

        self.create_timer(self.timer_period_sec, self._on_timer)

        self.get_logger().info(
            f'Loaded {len(self.samples)} command samples from {self.trace_file}. '
            f'Publishing to {self.publish_topic} after {self.start_delay_sec:.3f}s delay.'
        )

    def _resolve_trace_file(self, trace_file: str, trace_name: str) -> Path:
        if trace_file:
            return Path(trace_file).expanduser().resolve()

        if not trace_name:
            raise ValueError('Either "trace_file" or "trace_name" must be provided.')

        file_name = trace_name if trace_name.endswith('.csv') else f'{trace_name}.csv'
        try:
            package_share = Path(get_package_share_directory('hps_testing'))
        except PackageNotFoundError:
            package_share = Path(__file__).resolve().parents[1]
        return (package_share / 'command_traces' / file_name).resolve()

    def _load_trace(self, trace_file: Path) -> List[CommandTraceSample]:
        if not trace_file.exists():
            raise FileNotFoundError(f'Trace file not found: {trace_file}')

        samples: List[CommandTraceSample] = []
        with trace_file.open('r', newline='') as csv_file:
            reader = csv.DictReader(csv_file)
            required_columns = {'t', 'speed', 'steering'}
            missing = required_columns - set(reader.fieldnames or [])
            if missing:
                raise ValueError(f'Missing required CSV columns: {sorted(missing)}')

            for row in reader:
                t = float(row['t'])
                speed = float(row['speed'])
                angle = float(row['steering'])
                dv_state = int(row.get('dv_state', 0) or 0)
                samples.append(
                    CommandTraceSample(
                        time_from_start=t,
                        speed=speed,
                        angle=angle,
                        dv_state=dv_state,
                    )
                )

        if not samples:
            raise ValueError(f'No samples found in trace file: {trace_file}')

        previous_t = -1.0
        for sample in samples:
            if sample.time_from_start < 0.0:
                raise ValueError('Trace time must be non-negative.')
            if sample.time_from_start < previous_t:
                raise ValueError('Trace times must be non-decreasing.')
            previous_t = sample.time_from_start

        return samples

    def _publish_sample(self, sample: CommandTraceSample) -> None:
        msg = Command()
        msg.speed = sample.speed
        msg.angle = sample.angle
        msg.dv_state = sample.dv_state
        self.publisher.publish(msg)
        self._last_msg = msg

        if self.announce_each_sample:
            self.get_logger().info(
                f'Published sample t={sample.time_from_start:.3f}s '
                f'speed={sample.speed:.3f} angle={sample.angle:.3f} dv_state={sample.dv_state}'
            )

    def _reset_replay(self) -> None:
        self._sample_index = 0
        self._started = False
        self._finished = False
        self._start_monotonic = monotonic() + self.start_delay_sec

    def _publish_zero_command(self) -> None:
        msg = Command()
        self.publisher.publish(msg)
        self._last_msg = msg

    def _on_timer(self) -> None:
        now = monotonic()
        if self._finished:
            if self.hold_last_command:
                self.publisher.publish(self._last_msg)
            return

        if now < self._start_monotonic:
            return

        if not self._started:
            self._started = True
            self.get_logger().info('Command trace replay started.')

        replay_time = now - self._start_monotonic

        while self._sample_index < len(self.samples):
            sample = self.samples[self._sample_index]
            if sample.time_from_start > replay_time:
                break
            self._publish_sample(sample)
            self._sample_index += 1

        if self._sample_index < len(self.samples):
            return

        if self.loop:
            self.get_logger().info('Command trace replay completed, restarting because loop=true.')
            self._reset_replay()
            return

        self._finished = True
        duration = self.samples[-1].time_from_start
        self.get_logger().info(f'Command trace replay completed at t={duration:.3f}s.')

        if not self.hold_last_command:
            self._publish_zero_command()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = CommandReplayNode()
        rclpy.spin(node)
    except Exception as exc:
        if rclpy.ok():
            if node is None:
                temp_node = rclpy.create_node('command_replay_node_error')
                temp_node.get_logger().error(str(exc))
                temp_node.destroy_node()
            else:
                node.get_logger().error(str(exc))
        raise
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
