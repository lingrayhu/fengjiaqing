"""Recolor Gazebo's built-in laser ray visualization for each robot."""

import subprocess
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


COLORS = {
    'robot1': 'Gazebo/RedTransparent',
    'robot2': 'Gazebo/BlueTransparent',
    'robot3': 'Gazebo/YellowTransparent',
}


class LaserColors(Node):
    def __init__(self):
        super().__init__('laser_colors')
        robots = self.declare_parameter('robots', 'robot1,robot2,robot3').value
        self.robots = [name.strip() for name in robots.split(',') if name.strip()]
        self.pending = set(self.robots) & set(COLORS)
        self.scan_seen = {}
        self.deadline = time.monotonic() + 90.0
        for name in self.pending:
            self.create_subscription(
                LaserScan, f'/{name}/scan',
                lambda _msg, n=name: self.scan_seen.setdefault(n, time.monotonic()),
                qos_profile_sensor_data,
            )
        self.create_timer(0.5, self.apply_colors)

    def run_gz(self, *args):
        try:
            return subprocess.run(
                ['gz', *args], capture_output=True, text=True, timeout=5,
            )
        except Exception:
            return None

    def gazebo_lidar_topic(self, name):
        result = self.run_gz('topic', '-l')
        if result is None or result.returncode != 0:
            return None
        suffix = f'/{name}/base_link/lidar/scan'
        for line in result.stdout.splitlines():
            topic = line.strip()
            if topic.endswith(suffix) and '/gazebo/' in topic:
                return topic
        return None

    def gazebo_visual_ready(self, topic):
        result = self.run_gz('topic', '-i', topic)
        if result is None or result.returncode != 0 or 'Subscribers:' not in result.stdout:
            return False
        return bool(result.stdout.split('Subscribers:', 1)[1].strip())

    def apply_color(self, name, lidar_topic):
        visual = f'{name}::base_link::lidar_GUIONLY_laser_vis'
        message = (
            f'name: "{visual}" parent_name: "{name}::base_link" '
            f'material {{ lighting: false script {{ name: "{COLORS[name]}" }} }}'
        )
        visual_topic = lidar_topic.rsplit('/', 4)[0] + '/visual'
        result = self.run_gz('topic', '-p', visual_topic, '-m', message)
        if result is None or result.returncode != 0:
            detail = '' if result is None else (result.stderr.strip() or result.stdout.strip())
            self.get_logger().warning(f'{name} Gazebo 激光着色失败: {detail}')
            return False
        return True

    def apply_colors(self):
        if time.monotonic() > self.deadline:
            self.get_logger().warning('等待 Gazebo 激光可视化超时，跳过着色')
            self.pending.clear()
            return
        for name in list(self.pending):
            seen_at = self.scan_seen.get(name)
            if seen_at is None or time.monotonic() - seen_at < 2.0:
                continue
            lidar_topic = self.gazebo_lidar_topic(name)
            if lidar_topic is None or not self.gazebo_visual_ready(lidar_topic):
                continue
            if self.apply_color(name, lidar_topic):
                self.pending.discard(name)
                self.get_logger().info(f'{name} Gazebo 激光颜色: {COLORS[name]}')


def main(args=None):
    rclpy.init(args=args)
    node = LaserColors()
    try:
        while rclpy.ok() and node.pending:
            rclpy.spin_once(node, timeout_sec=0.2)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
