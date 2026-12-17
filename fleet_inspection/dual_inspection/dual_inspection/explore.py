"""Frontier exploration of the live SLAM grid using NavigateToPose."""

import csv
import json
import math
from pathlib import Path
import time

import numpy as np
from PIL import Image
from scipy import ndimage
import yaml

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

NEIGHBORS = ndimage.generate_binary_structure(2, 1)


def yaw(rotation):
    return math.atan2(2 * (rotation.w * rotation.z + rotation.x * rotation.y),
                      1 - 2 * (rotation.y ** 2 + rotation.z ** 2))


def transform_xy(x, y, transform):
    angle = yaw(transform.rotation)
    return (transform.translation.x + math.cos(angle) * x - math.sin(angle) * y,
            transform.translation.y + math.sin(angle) * x + math.cos(angle) * y)


def grid_data(message):
    info = message.info
    origin = np.array([info.origin.position.x, info.origin.position.y])
    cells = np.array(message.data, dtype=np.int8).reshape(info.height, info.width)
    return cells, origin, info.resolution


def frontiers(cells, origin, resolution, position, previous):
    """Rank reachable free viewpoints beside sufficiently large frontiers."""
    free = (cells >= 0) & (cells < 50)
    unknown = cells < 0
    obstacle_distance = ndimage.distance_transform_edt(cells < 50) * resolution
    boundary = unknown & ndimage.binary_dilation(free, NEIGHBORS) & (obstacle_distance >= 0.13)
    labels, _ = ndimage.label(boundary, structure=np.ones((3, 3)))
    sizes = np.bincount(labels.ravel())
    sizes[0] = 0
    large = sizes[labels] >= math.ceil(0.44 / resolution)
    if not large.any():
        return []

    walkable = free & (obstacle_distance >= 0.25)
    components, _ = ndimage.label(walkable, NEIGHBORS)
    rr, cc = np.nonzero(walkable)
    if not len(rr):
        return []
    xy = origin + resolution * (np.column_stack((cc, rr)) + 0.5)
    travel = np.linalg.norm(xy - position, axis=1)
    closest = travel.argmin()
    if travel[closest] > 0.60:
        return []

    gap, nearest = ndimage.distance_transform_edt(~large, return_indices=True)
    stride = max(1, round(0.16 / resolution))
    valid = ((components[rr, cc] == components[rr[closest], cc[closest]])
             & (rr % stride == 0) & (cc % stride == 0)
             & (gap[rr, cc] * resolution >= 0.29)
             & (gap[rr, cc] * resolution <= 1.15)
             & (obstacle_distance[rr, cc] >= 0.37) & (travel >= 0.66))
    for visited in previous:
        valid &= np.linalg.norm(xy - visited, axis=1) >= 0.86
    rr, cc, xy, travel = rr[valid], cc[valid], xy[valid], travel[valid]
    if not len(rr):
        return []

    target_r, target_c = nearest[:, rr, cc]
    frontier_ids = labels[target_r, target_c]
    # Prefer large frontiers nearby. The goal stays on the known side so Nav2
    # can plan to it with unknown-space traversal disabled.
    score = travel - 1.15 * np.minimum(sizes[frontier_ids] * resolution, 4.0)
    order = np.argsort(score)
    selected = {}
    for index in order:
        key = int(frontier_ids[index])
        if key not in selected:
            dx, dy = target_c[index] - cc[index], target_r[index] - rr[index]
            selected[key] = (xy[index], math.atan2(dy, dx), sizes[key] * resolution)
    return list(selected.values())


class Explorer(Node):
    def __init__(self):
        super().__init__('office_explorer')
        self.output = Path(self.declare_parameter('output_dir', './exploration').value)
        self.output.mkdir(parents=True, exist_ok=True)
        self.limit = float(self.declare_parameter('max_exploration_seconds', 420.0).value)
        self.map = None
        self.home = None
        self.home_yaw = 0.0
        self.pose = None
        self.history = []
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.action = ActionClient(self, NavigateToPose, '/robot1/navigate_to_pose')
        self.cmd = self.create_publisher(Twist, '/robot1/cmd_vel', 10)
        self.target = self.create_publisher(
            PoseStamped, '/exploration/target',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.lifecycle = [self.create_client(GetState, f'/robot1/{name}/get_state')
                          for name in ('bt_navigator', 'behavior_server')]
        self.create_subscription(OccupancyGrid, '/map', self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Odometry, '/robot1/odom', self.on_odom, 10)

    def on_map(self, message):
        self.map = message

    def on_odom(self, message):
        pose = message.pose.pose
        self.pose = np.array([pose.position.x, pose.position.y])
        if self.home is None:
            self.home = self.pose.copy()
            self.home_yaw = yaw(pose.orientation)

    def spin_for(self, seconds):
        until = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < until:
            rclpy.spin_once(self, timeout_sec=0.1)

    def lookup(self, target, source):
        try:
            return self.buffer.lookup_transform(target, source, Time()).transform
        except TransformException:
            return None

    def navigate(self, position, heading, timeout=28.0):
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = map(float, position)
        goal.pose.pose.orientation.z = math.sin(heading / 2)
        goal.pose.pose.orientation.w = math.cos(heading / 2)
        self.target.publish(goal.pose)
        return self.execute(self.action, goal, timeout)

    def execute(self, action, goal, timeout):
        pending = action.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, pending, timeout_sec=10.0)
        if not pending.done():
            raise RuntimeError('Nav2 did not acknowledge the exploration goal.')
        handle = pending.result()
        if not handle.accepted:
            return False
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result, timeout_sec=timeout)
        if not result.done():
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, cancel, timeout_sec=5.0)
            rclpy.spin_until_future_complete(self, result, timeout_sec=6.0)
            if not result.done():
                raise RuntimeError('Nav2 did not stop the timed-out exploration goal.')
        return result.result().status == GoalStatus.STATUS_SUCCEEDED

    def record(self, event, position=None):
        cells, _, res = grid_data(self.map)
        row = {
            'elapsed_sim_s': round((self.get_clock().now() - self.started).nanoseconds / 1e9, 1),
            'event': event, 'x': '' if position is None else round(float(position[0]), 3),
            'y': '' if position is None else round(float(position[1]), 3),
            'known_area_m2': round(float((cells >= 0).sum()) * res ** 2, 2),
            'known_free_m2': round(float(((cells >= 0) & (cells < 50)).sum()) * res ** 2, 2),
        }
        self.history.append(row)
        self.get_logger().info(f"{event} | 已知空地 {row['known_free_m2']:.2f} m² | {row['x']}, {row['y']}")

    def active(self, client):
        if not client.service_is_ready():
            return False
        pending = client.call_async(GetState.Request())
        rclpy.spin_until_future_complete(self, pending, timeout_sec=1)
        if not pending.done():
            client.remove_pending_request(pending)
            return False
        return pending.result().current_state.label == 'active'

    def save_grid(self):
        cells, origin, res = grid_data(self.map)
        alignment = self.lookup('robot1/odom', 'map')
        if alignment is None:
            raise RuntimeError('Cannot align the SLAM map to Office coordinates.')
        # Transform into the original Gazebo odometry coordinates used by the
        # inspection waypoints. Resample to a zero-yaw Nav2 map.
        angle = yaw(alignment.rotation)
        rotation = np.array([[math.cos(angle), -math.sin(angle)],
                             [math.sin(angle), math.cos(angle)]])
        tx = np.array([alignment.translation.x, alignment.translation.y])
        height, width = cells.shape
        corners = (origin + res * np.array([[0, 0], [0, height], [width, 0], [width, height]]))
        corners = corners @ rotation.T + tx
        lower = np.floor(corners.min(axis=0) / res) * res
        size = np.ceil((corners.max(axis=0) - lower) / res).astype(int)
        y, x = np.indices((size[1], size[0]))
        xy = (lower + res * (np.stack((x, y), axis=-1) + 0.5) - tx) @ rotation
        indices = np.floor((xy - origin) / res).astype(int)
        col, row = indices[..., 0], indices[..., 1]
        valid = (col >= 0) & (col < width) & (row >= 0) & (row < height)
        pixels = np.full(x.shape, 205, dtype=np.uint8)
        values = cells[row[valid], col[valid]]
        pixels[valid] = np.where(values < 0, 205, np.where(values < 50, 254, 0))
        Image.fromarray(np.flipud(pixels)).save(self.output / 'office_explored.pgm')
        (self.output / 'office_explored.yaml').write_text(yaml.safe_dump({
            'image': 'office_explored.pgm', 'mode': 'trinary', 'resolution': res,
            'origin': [float(lower[0]), float(lower[1]), 0.0],
            'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.196,
        }))

    def bootstrap(self):
        """Move a short distance so slam_toolbox inserts the first scan nodes."""
        start = self.pose.copy()
        twist = Twist()
        twist.linear.x = 0.16
        deadline = time.monotonic() + 8.0
        while rclpy.ok() and time.monotonic() < deadline:
            if self.pose is not None and np.linalg.norm(self.pose - start) >= 0.40:
                break
            self.cmd.publish(twist)
            self.spin_for(0.1)
        self.cmd.publish(Twist())
        self.spin_for(1.5)

    def run(self):
        deadline = time.monotonic() + 55
        while (self.map is None or self.home is None or self.pose is None
               or not self.action.server_is_ready()
               or not self.lookup('map', 'robot1/base_link')
               or not all(self.active(client) for client in self.lifecycle)):
            if time.monotonic() >= deadline:
                raise RuntimeError('The live SLAM grid, robot pose or Nav2 action is unavailable.')
            self.spin_for(0.2)
        self.started = self.get_clock().now()
        self.record('开始自主探索')
        self.bootstrap()
        self.record('初始地图建立完成')
        visited = []
        completed = False
        until = time.monotonic() + self.limit
        while time.monotonic() < until:
            robot = self.lookup('map', 'robot1/base_link')
            if robot is None:
                self.spin_for(0.5)
                continue
            xy = np.array([robot.translation.x, robot.translation.y])
            choices = frontiers(*grid_data(self.map), xy, visited)
            if not choices:
                self.spin_for(2.0)
                choices = frontiers(*grid_data(self.map), xy, visited)
                if not choices:
                    completed = True
                    break
            target, heading, extent = choices[0]
            visited.append(target)
            self.get_logger().info(f'选中前沿 {extent:.2f} m，向 Nav2 发送目标')
            self.record('前沿目标', target)
            reached = self.navigate(target, heading)
            self.spin_for(1.4)
            self.record('前沿到达' if reached else '跳过不可达前沿', target)

        alignment = self.lookup('map', 'robot1/odom')
        if alignment is None:
            raise RuntimeError('Cannot locate the starting pose on the live map.')
        home = transform_xy(*self.home, alignment)
        self.record('返回起点', home)
        returned = self.navigate(home, yaw(alignment.rotation) + self.home_yaw, timeout=95.0)
        self.spin_for(2.0)
        self.record('归位完成' if returned else '归位未完成', home)
        self.save_grid()
        with (self.output / 'coverage.csv').open('w', newline='') as csv_file:
            writer = csv.DictWriter(csv_file, fieldnames=self.history[0])
            writer.writeheader()
            writer.writerows(self.history)
        result = {
            'success': completed and returned and any(row['event'] == '前沿到达' for row in self.history),
            'termination': 'no_reachable_frontier' if completed else 'time_limit',
            'returned': returned, 'frontier_goals': len(visited),
            'frontiers_reached': sum(row['event'] == '前沿到达' for row in self.history),
            'initial_known_free_m2': self.history[0]['known_free_m2'],
            'final_known_free_m2': self.history[-1]['known_free_m2'],
            'elapsed_sim_s': self.history[-1]['elapsed_sim_s'],
        }
        (self.output / 'exploration_summary.json').write_text(json.dumps(result, indent=2))
        self.get_logger().info(f'探索结果 {result} | {self.output}')
        return result['success']


def main():
    rclpy.init()
    node = Explorer()
    try:
        return 0 if node.run() else 1
    except (RuntimeError, OSError) as error:
        node.get_logger().error(str(error))
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
