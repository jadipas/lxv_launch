#!/usr/bin/env python3

import datetime
import json
import os
import signal
import subprocess
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.parameter import Parameter
from std_msgs.msg import String

try:
    import yaml
except ImportError:
    yaml = None


class RosbagControlNode(Node):
    def __init__(self):
        super().__init__('rosbag_control')

        self._bag_output_path = self.declare_parameter('bag_output_path', '').value
        self.declare_parameter('bag_topics', Parameter.Type.STRING_ARRAY)
        self._bag_topics = list(self.get_parameter('bag_topics').value)
        self._control_topic = self.declare_parameter(
            'control_topic', '/task_state/rosbag_control'
        ).value
        self._auto_start = self.declare_parameter('auto_start', True).value
        self._new_session_per_start = self.declare_parameter(
            'new_session_per_start', True
        ).value
        self._session_name_format = self.declare_parameter(
            'session_name_format', '%Y%m%d_%H%M%S_%f'
        ).value
        self._launch_arguments_json = self.declare_parameter('launch_arguments_json', '').value
        self._metadata_filename = self.declare_parameter(
            'metadata_filename', 'session_metadata.yaml'
        ).value
        self._write_metadata_on_stop = self.declare_parameter(
            'write_metadata_on_stop', True
        ).value

        self._proc = None
        self._recording = False
        self._metadata_written = False
        self._active_bag_path = None

        qos_profile = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._sub = self.create_subscription(
            String, self._control_topic, self._on_control, qos_profile
        )

        if self._auto_start:
            self.start_recording()

    def _on_control(self, msg: String):
        command = msg.data.strip().lower()
        if command in ('start', 'record', 'on'):
            self.start_recording()
        elif command in ('stop', 'done', 'off', 'finish'):
            self.stop_recording()

    def start_recording(self):
        if self._recording:
            return
        if not self._bag_output_path:
            self.get_logger().error('bag_output_path is empty; cannot start recording')
            return
        if not self._bag_topics:
            self.get_logger().error('bag_topics is empty; cannot start recording')
            return

        self._active_bag_path = self._resolve_bag_output_path()
        self._metadata_written = False

        cmd = ['ros2', 'bag', 'record', '-o', self._active_bag_path, *self._bag_topics]

        self.get_logger().info(f'Starting rosbag recording: {self._active_bag_path}')
        try:
            self._proc = subprocess.Popen(cmd, preexec_fn=os.setsid)
            self._recording = True
        except Exception as exc:
            self._proc = None
            self._recording = False
            self._active_bag_path = None
            self.get_logger().error(f'Failed to start rosbag recording: {exc}')

    def stop_recording(self):
        if not self._recording:
            return

        if self._proc and self._proc.poll() is None:
            self.get_logger().info('Stopping rosbag recording')
            self._terminate_process_group(self._proc)
        else:
            self.get_logger().warning('Rosbag process already stopped')

        self._recording = False
        self._proc = None
        self._maybe_write_metadata()
        self._active_bag_path = None

    def _terminate_process_group(self, proc: subprocess.Popen):
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        except ProcessLookupError:
            return

        try:
            proc.wait(timeout=10.0)
            return
        except subprocess.TimeoutExpired:
            self.get_logger().warning('Rosbag did not exit on SIGINT; sending SIGTERM')

        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
        except ProcessLookupError:
            return

        try:
            proc.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            self.get_logger().error('Rosbag did not exit on SIGTERM; sending SIGKILL')
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except ProcessLookupError:
                return

    def _maybe_write_metadata(self):
        if not self._write_metadata_on_stop:
            return
        if self._metadata_written:
            return
        if not self._active_bag_path:
            return

        metadata = {
            'bag_path': self._active_bag_path,
            'recorded_topics': list(self._bag_topics),
            'timestamp': datetime.datetime.now().isoformat(),
        }

        if self._launch_arguments_json:
            try:
                metadata['launch_arguments'] = json.loads(self._launch_arguments_json)
            except json.JSONDecodeError as exc:
                self.get_logger().warn(f'Failed to parse launch_arguments_json: {exc}')

        if yaml is None:
            self.get_logger().warning('PyYAML not available; skipping metadata write')
            return

        metadata_path = os.path.join(self._active_bag_path, self._metadata_filename)
        try:
            with open(metadata_path, 'w', encoding='utf-8') as metadata_file:
                yaml.safe_dump(metadata, metadata_file, sort_keys=True)
            self._metadata_written = True
        except OSError as exc:
            self.get_logger().error(f'Failed to write metadata: {exc}')

    def _resolve_bag_output_path(self) -> str:
        if self._new_session_per_start:
            os.makedirs(self._bag_output_path, exist_ok=True)
            timestamp = datetime.datetime.now().strftime(self._session_name_format)
            candidate = os.path.join(self._bag_output_path, timestamp)
        else:
            candidate = self._bag_output_path

        candidate = self._ensure_unique_path(candidate)
        parent_dir = os.path.dirname(candidate)
        if parent_dir:
            os.makedirs(parent_dir, exist_ok=True)
        return candidate

    @staticmethod
    def _ensure_unique_path(base_path: str) -> str:
        if not os.path.exists(base_path):
            return base_path

        index = 0
        while True:
            candidate = f'{base_path}_{index}'
            if not os.path.exists(candidate):
                return candidate
            index += 1


def main(argv=None):
    rclpy.init(args=argv)
    node = RosbagControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_recording()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main(sys.argv)
