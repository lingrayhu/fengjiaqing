"""ROS 2 coordinator for the lab inspection demo."""

from dataclasses import dataclass, field
from datetime import datetime
import csv
import json
import math
from pathlib import Path

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path as PathMessage
from nav2_msgs.action import FollowPath, NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.task import Future
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray

from dual_inspection.office import BAYS, HOMES, STATIONS, crossing_segment, inside_corridor
from dual_inspection.visualization import make_markers


@dataclass(frozen=True)
class Task:
    station: str
    dwell: float = 1.5

    @property
    def side(self):
        return 'W' if self.station.startswith('W') or self.station == 'robot1' else 'E'

    @property
    def pose(self):
        return HOMES[self.station] if self.station in HOMES else STATIONS[self.station]


@dataclass
class Robot:
    name: str
    side: str
    queue: list[Task]
    position: tuple[float, float] | None = None
    task: Task | None = None
    phase: str = 'initializing'
    due: float = 0.0
    wait_since: float | None = None
    total_wait: float = 0.0
    route: str | None = None
    navigation_ready: bool = False
    checking_state: bool = False
    trail: list[tuple[float, float]] = field(default_factory=list)
    distance_remaining: float | None = None
    odometry: tuple[float, float] | None = None


def make_fleet(e2_dwell=4.0):
    return [
        Robot('robot1', 'W', [Task('W1'), Task('W2'), Task('robot1', 0.0)]),
        Robot('robot2', 'E', [Task('E1', 22.0), Task('E2', e2_dwell), Task('W3'), Task('robot2', 0.0)]),
    ]


class Dispatcher(Node):
    def __init__(self):
        super().__init__('inspection_dispatcher')
        self.world_localization = self.declare_parameter('world_localization', False).value
        self.auto_shutdown = self.declare_parameter('auto_shutdown', False).value
        self.shutdown_delay = self.declare_parameter('shutdown_delay', 5.0).value
        self.shutdown_complete = Future()
        self.policy = self.declare_parameter('policy', 'dynamic').value
        self.auto_inject = self.declare_parameter('auto_inject', True).value
        self.inject_delay = self.declare_parameter('inject_delay', 0.0).value
        self.start_delay = self.declare_parameter('start_delay', 0.0).value
        self.ready_since = None
        stamp = datetime.now().strftime('%Y%m%d-%H%M%S-%f')
        self.output = Path(self.declare_parameter('output_dir', './inspection_runs').value) / stamp
        self.output.mkdir(parents=True)
        self.robots = make_fleet(self.declare_parameter('e2_dwell', 4.0).value)
        self.navigation = {}
        self.follow = {}
        self.lifecycle = {}
        self.urgent = None
        self.priority_decision = None
        self.traffic_decision = None
        self.ended_at = None
        self.inject_at = None
        self.urgent_completed = None
        self.corridor_owner = None
        self.corridor_due = 0.0
        self.started_at = None
        self.completed = {}
        self.crossings = []
        self.stopped = False
        self.finished = False
        self.overlap_observed = False
        static_qos = QoSProfile(depth=16, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.tf = self.create_publisher(TFMessage, '/tf', 50)
        self.tf_static = self.create_publisher(TFMessage, '/tf_static', static_qos)
        self.marker_publisher = self.create_publisher(MarkerArray, '/inspection/markers', 10)
        self.status_publisher = self.create_publisher(String, '/inspection/status', static_qos)
        for robot in self.robots:
            prefix = '/' + robot.name
            self.navigation[robot.name] = ActionClient(self, NavigateToPose, prefix + '/navigate_to_pose')
            self.follow[robot.name] = ActionClient(self, FollowPath, prefix + '/follow_path')
            self.lifecycle[robot.name] = self.create_client(GetState, prefix + '/bt_navigator/get_state')
            self.create_subscription(
                PoseWithCovarianceStamped, prefix + '/amcl_pose',
                lambda message, r=robot: self.on_pose(r, message), static_qos,
            )
            self.create_subscription(
                Odometry, prefix + '/odom', lambda message, r=robot: self.on_odometry(r, message), 10,
            )
            self.create_subscription(TFMessage, prefix + '/tf', self.tf.publish, 50)
            self.create_subscription(TFMessage, prefix + '/tf_static', self.tf_static.publish, static_qos)
        self.create_service(Trigger, '/inspection/request_priority', self.request_priority)
        self.create_timer(0.20, self.tick)
        self.event('readying', detail=f'{self.policy}; localization='
                   f'{"world" if self.world_localization else "amcl"}')

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def event(self, event, robot='', station='', detail=''):
        record = [round(self.now(), 3), event, robot, station, detail]
        path = self.output / 'events.csv'
        new = not path.exists()
        with path.open('a', newline='') as stream:
            writer = csv.writer(stream)
            if new:
                writer.writerow(['sim_time_s', 'event', 'robot', 'station', 'detail'])
            writer.writerow(record)
        self.get_logger().info(' | '.join(str(value) for value in record if value != ''))

    def on_pose(self, robot, message):
        if not self.world_localization:
            self.update_position(robot, message.pose.pose.position)

    def update_position(self, robot, point):
        robot.position = (point.x, point.y)
        if not robot.trail or math.dist(robot.trail[-1], robot.position) > 0.10:
            robot.trail.append(robot.position)

    def on_odometry(self, robot, message):
        point = message.pose.pose.position
        robot.odometry = (point.x, point.y)
        if self.world_localization:
            self.update_position(robot, point)

    def pose_detail(self, robot):
        def coordinates(position):
            return f'{position[0]:.2f},{position[1]:.2f}' if position else 'unavailable'

        return f'map_xy={coordinates(robot.position)} odom_xy={coordinates(robot.odometry)}'

    def check_lifecycle(self, robot):
        client = self.lifecycle[robot.name]
        if robot.checking_state or not client.service_is_ready():
            return
        robot.checking_state = True
        future = client.call_async(GetState.Request())

        def done(result):
            robot.checking_state = False
            try:
                robot.navigation_ready = result.result().current_state.label == 'active'
            except Exception as error:
                self.get_logger().warning(f'{robot.name} lifecycle check: {error}')

        future.add_done_callback(done)

    def estimate(self, robot, urgent):
        position = robot.position
        remaining = 0.0
        side = robot.side
        if robot.task:
            if robot.phase == 'inspecting':
                remaining = max(0.0, robot.due - self.now())
            else:
                remaining = self.travel_seconds(position, side, robot.task)
                remaining += robot.task.dwell
            side = robot.task.side
            position = robot.task.pose[:2]
        return remaining + self.travel_seconds(position, side, urgent) + urgent.dwell

    def travel_seconds(self, position, side, task):
        if side == task.side:
            return math.dist(position, task.pose[:2]) / 0.5
        near = self.route_seconds(position, side, task, 'corridor')
        far = self.route_seconds(position, side, task, 'bypass')
        wait = max(0.0, self.corridor_due - self.now()) if self.corridor_owner else 0.0
        return min(near + wait, far)

    def route_seconds(self, position, side, task, route):
        entry, exit_point = crossing_segment(side, route)
        return (math.dist(position, entry) + math.dist(entry, exit_point)
                + math.dist(exit_point, task.pose[:2])) / 0.5

    def request_priority(self, request, response):
        if self.started_at is None or self.finished or self.stopped or self.urgent:
            response.success = False
            response.message = 'Request is available once during the running mission.'
            return response
        response.success = True
        response.message = self.assign_priority()
        return response

    def assign_priority(self):
        priority = Task('E3', 2.0)
        estimates = [(self.estimate(robot, priority), robot) for robot in self.robots]
        selected = min(estimates, key=lambda choice: choice[0])[1] if self.policy == 'dynamic' else self.robots[1]
        selected.queue.insert(0, priority)
        self.urgent = self.now()
        self.priority_decision = {
            'robot': selected.name, 'station': priority.station,
            'estimate_seconds': {robot.name: round(seconds, 1) for seconds, robot in estimates},
        }
        comparison = ', '.join(f'{robot.name}={seconds:.1f}s' for seconds, robot in estimates)
        self.event('priority_assigned', selected.name, priority.station, comparison)
        return f'E3 assigned to {selected.name} ({comparison})'

    def pose(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.orientation.z = math.sin(yaw / 2)
        pose.pose.orientation.w = math.cos(yaw / 2)
        return pose

    def send(self, robot, client, goal, phase, after):
        robot.phase = phase
        robot.distance_remaining = None

        def feedback(message):
            robot.distance_remaining = message.feedback.distance_to_goal if isinstance(
                goal, FollowPath.Goal
            ) else message.feedback.distance_remaining

        pending = client.send_goal_async(goal, feedback_callback=feedback)

        def receive(handle_future):
            try:
                handle = handle_future.result()
                if not handle.accepted:
                    self.fail(robot, phase, 'goal rejected')
                    return
                handle.get_result_async().add_done_callback(complete)
            except Exception as error:
                self.fail(robot, phase, str(error))

        def complete(result_future):
            robot.distance_remaining = None
            try:
                status = result_future.result().status
                if status == GoalStatus.STATUS_SUCCEEDED:
                    if not self.stopped:
                        after(robot)
                else:
                    self.fail(robot, phase, f'action status {status}')
            except Exception as error:
                self.fail(robot, phase, str(error))

        pending.add_done_callback(receive)

    def navigate(self, robot, pose, phase, after):
        goal = NavigateToPose.Goal()
        goal.pose = self.pose(*pose)
        self.send(robot, self.navigation[robot.name], goal, phase, after)

    def follow_segment(self, robot, start, end, after):
        angle = math.atan2(end[1] - start[1], end[0] - start[0])
        path = PathMessage()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        count = math.ceil(math.dist(start, end) / 0.10)
        for index in range(count + 1):
            x = start[0] + (end[0] - start[0]) * index / count
            y = start[1] + (end[1] - start[1]) * index / count
            path.poses.append(self.pose(x, y, angle))
        goal = FollowPath.Goal()
        goal.path = path
        goal.controller_id = 'FollowPath'
        goal.goal_checker_id = 'general_goal_checker'
        self.send(robot, self.follow[robot.name], goal, 'crossing_' + robot.route, after)

    def go_to_station(self, robot):
        self.navigate(robot, robot.task.pose, 'going_to_station', self.at_station)

    def at_station(self, robot):
        robot.phase = 'inspecting'
        robot.due = self.now() + robot.task.dwell
        self.event('at_station', robot.name, robot.task.station, self.pose_detail(robot))
        if robot.task.station == 'E1':
            self.inject_at = self.now() + self.inject_delay

    def finish_station(self, robot):
        name = robot.task.station
        self.completed[name] = {'robot': robot.name, 'time_s': round(self.now(), 3)}
        if name == 'E3':
            self.urgent_completed = self.now()
        self.event('station_complete' if name in STATIONS else 'returned_home', robot.name, name)
        robot.task = None
        robot.phase = 'idle'

    def ready_to_cross(self, robot):
        robot.phase = 'waiting_for_route'
        robot.wait_since = self.now()

    def begin_crossing(self, robot, route):
        robot.total_wait += self.now() - robot.wait_since
        robot.wait_since = None
        robot.route = route
        west = robot.side == 'W'
        direction = 0.0 if west else math.pi
        start, end = crossing_segment(robot.side, route)
        if route == 'corridor':
            self.corridor_owner = robot.name
            approach = math.dist(robot.position, start) / 0.5
            self.corridor_due = self.now() + approach + math.dist(start, end) / 0.5 + 3.0
        self.event('route_selected', robot.name, robot.task.station, route)

        def at_entry(current):
            self.event('crossing_enter', current.name, current.task.station, route)
            self.follow_segment(current, start, end, self.finish_crossing)

        self.navigate(robot, (*start, direction), 'approaching_' + route, at_entry)

    def finish_crossing(self, robot):
        if not self.exit_confirmed(robot):
            robot.phase = 'confirming_exit'
            robot.due = self.now() + 2.0
            return
        self.release_route(robot)

    def exit_confirmed(self, robot):
        _, exit_point = crossing_segment(robot.side, robot.route)
        return robot.position is not None and math.dist(robot.position, exit_point) <= 0.35

    def release_route(self, robot):
        route = robot.route
        if self.corridor_owner == robot.name:
            self.corridor_owner = None
        self.crossings.append({'robot': robot.name, 'route': route, 'destination': robot.task.side})
        self.event('crossing_exit', robot.name, robot.task.station, route)
        self.event('exit_pose', robot.name, robot.task.station, self.pose_detail(robot))
        robot.side = robot.task.side
        robot.route = None
        self.go_to_station(robot)

    def choose_routes(self):
        waiting = sorted(
            (robot for robot in self.robots if robot.phase in ('waiting_for_route', 'waiting_for_corridor')),
            key=lambda robot: robot.wait_since,
        )
        for robot in waiting:
            if self.corridor_owner is None:
                self.begin_crossing(robot, 'corridor')
                continue
            remaining = max(0.0, self.corridor_due - self.now())
            bay = BAYS[robot.side][robot.name][:2]
            bypass_detour = (
                self.route_seconds(bay, robot.side, robot.task, 'bypass')
                - self.route_seconds(bay, robot.side, robot.task, 'corridor')
            )
            bypass_clear = not any(other.route == 'bypass' for other in self.robots)
            use_bypass = self.policy == 'dynamic' and bypass_clear and remaining > bypass_detour
            if robot.phase == 'waiting_for_route' or use_bypass:
                self.traffic_decision = {
                    'robot': robot.name, 'owner': self.corridor_owner,
                    'station': robot.task.station, 'decision': 'bypass' if use_bypass else 'wait',
                    'wait_seconds': round(remaining, 1), 'detour_seconds': round(bypass_detour, 1),
                }
            if robot.phase == 'waiting_for_route':
                self.event(
                    'corridor_busy', robot.name, robot.task.station,
                    f'owner={self.corridor_owner}, wait={remaining:.1f}s, detour={bypass_detour:.1f}s',
                )
                robot.phase = 'waiting_for_corridor'
            if use_bypass:
                self.begin_crossing(robot, 'bypass')

    def fail(self, robot, phase, detail):
        if not self.stopped:
            self.stopped = True
            station = robot.task.station if robot.task else ''
            self.event('mission_stopped', robot.name, station,
                       f'{phase}: {detail}; {self.pose_detail(robot)}')
            self.write_summary(False)

    def write_summary(self, success):
        self.ended_at = self.now()
        summary = {
            'success': success, 'policy': self.policy, 'completed': self.completed,
            'crossings': self.crossings, 'corridor_overlap_observed': self.overlap_observed,
            'wait_seconds': {r.name: round(r.total_wait, 2) for r in self.robots},
            'makespan_seconds': round(self.ended_at - self.started_at, 2),
            'priority_response_seconds': (
                round(self.urgent_completed - self.urgent, 2) if self.urgent_completed is not None else None
            ),
        }
        (self.output / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
        if self.auto_shutdown:
            delay = max(0.1, self.shutdown_delay) if success else 0.1
            self.get_logger().info(f'Results saved. Closing simulation in {delay:g} s.')
            self.create_timer(delay, lambda: self.shutdown_complete.set_result(None),
                              clock=Clock(clock_type=ClockType.STEADY_TIME))

    def update_display(self):
        elapsed = (self.ended_at or self.now()) - self.started_at if self.started_at is not None else 0.0
        status = {
            'policy': self.policy, 'corridor': self.corridor_owner,
            'ready': self.started_at is not None, 'finished': self.finished, 'stopped': self.stopped,
            'start_in_seconds': (round(max(0.0, self.ready_since + self.start_delay - self.now()), 1)
                                 if self.ready_since is not None and self.started_at is None else None),
            'elapsed_seconds': round(elapsed, 1), 'completed': sorted(self.completed),
            'priority': self.priority_decision, 'traffic_decision': self.traffic_decision,
            'priority_response_seconds': (
                round(self.urgent_completed - self.urgent, 1) if self.urgent_completed is not None else None
            ),
            'robots': {
                robot.name: {
                    'phase': robot.phase, 'task': robot.task.station if robot.task else None,
                    'position': robot.position, 'route': robot.route, 'distance_remaining_m': robot.distance_remaining,
                    'hold_seconds': round(max(0.0, robot.due - self.now()), 1) if robot.phase == 'inspecting' else None,
                    'wait_seconds': round(robot.total_wait + (
                        self.now() - robot.wait_since if robot.wait_since is not None else 0.0
                    ), 1),
                    'queue': [task.station for task in robot.queue],
                } for robot in self.robots
            },
        }
        self.status_publisher.publish(String(data=json.dumps(status)))
        self.marker_publisher.publish(make_markers(self.robots, status))

    def tick(self):
        self.update_display()
        if self.finished or self.stopped:
            return
        if self.started_at is None:
            for robot in self.robots:
                if not robot.navigation_ready:
                    self.check_lifecycle(robot)
            if not all(r.navigation_ready and r.position and self.follow[r.name].server_is_ready()
                       for r in self.robots):
                return
            now = self.now()
            if self.ready_since is None:
                self.ready_since = now
                self.event('fleet_ready')
            if now - self.ready_since < self.start_delay:
                return
            self.started_at = now
            self.event('mission_started', detail=str(self.output))
            for robot in self.robots:
                robot.phase = 'idle'
        if all(r.position and inside_corridor(r.position)
               for r in self.robots) and not self.overlap_observed:
            self.overlap_observed = True
            self.event('corridor_overlap_observed')
        if self.auto_inject and self.inject_at is not None and not self.urgent and self.now() >= self.inject_at:
            self.assign_priority()
        for robot in self.robots:
            if robot.phase == 'confirming_exit':
                if self.exit_confirmed(robot):
                    self.release_route(robot)
                elif self.now() >= robot.due:
                    self.fail(robot, robot.phase, 'localized pose did not confirm exit')
            if self.stopped:
                return
            if robot.phase == 'inspecting' and self.now() >= robot.due:
                self.finish_station(robot)
            if robot.phase == 'idle' and robot.queue:
                if robot.queue[0].station in HOMES and self.urgent is None:
                    continue
                robot.task = robot.queue.pop(0)
                self.event('task_dispatched', robot.name, robot.task.station)
                if robot.side == robot.task.side:
                    self.go_to_station(robot)
                else:
                    self.navigate(robot, BAYS[robot.side][robot.name], 'going_to_bay', self.ready_to_cross)
        self.choose_routes()
        if not any(r.task or r.queue for r in self.robots) and self.urgent:
            self.finished = True
            self.event('mission_complete')
            self.write_summary(not self.overlap_observed)


def main():
    rclpy.init()
    node = Dispatcher()
    try:
        if node.auto_shutdown:
            rclpy.spin_until_future_complete(node, node.shutdown_complete)
        else:
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
