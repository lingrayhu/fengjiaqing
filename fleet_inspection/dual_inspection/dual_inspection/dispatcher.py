"""ROS 2 coordinator for the lab inspection demo."""

from dataclasses import dataclass
from datetime import datetime
import csv
import json
import math
from pathlib import Path

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
from nav_msgs.msg import Path as PathMessage
from nav2_msgs.action import FollowPath, NavigateToPose
from nav2_msgs.msg import SpeedLimit
import rclpy
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.task import Future
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray

from dual_inspection.energy import (
    Battery, CHARGE_PER_SECOND, DESIGN_SPEED, RESERVE_PERCENT, TARGET_PERCENT, choose_candidate,
)
from dual_inspection.formation import Formation
from dual_inspection.office import (
    BAYS, EAST_RETURN_CLEARANCE, HOMES, HOME_SIDES, STATIONS,
    crossing_segment, inside_corridor,
)
from dual_inspection.visualization import load_office_display_map, make_markers


EVENT_TITLES = {
    'readying': '等待 Gazebo 与 Nav2 就绪',
    'fleet_ready': '三车就绪，开始首轮分配',
    'route_assigned': '首轮路线分配',
    'priority_assigned': 'E3 加检分配',
    'after_charge_assigned': '补能后重新评估',
    'mission_started': '开始巡检',
    'task_dispatched': '下发导航任务',
    'at_station': '到达目标',
    'station_complete': '巡检完成',
    'route_selected': '获得通行权',
    'corridor_busy': '主通道占用，比较等待与绕行',
    'crossing_enter': '进入通道',
    'crossing_exit': '离开通道，释放通行权',
    'waiting_for_handoff': '已到西侧候车点，等待东侧返航路段放行',
    'east_approach_reserved': '预约主通道及东侧返航路段',
    'east_approach_released': '已驶离东侧共享路段，释放返航预约',
    'charge_dispatched': '前往充电点',
    'charge_started': '开始补能',
    'charge_complete': '补能完成',
    'returned_home': '已归位',
    'mission_complete': '任务结束，三车归位',
    'mission_stopped': '任务中止',
    'formation_charging': '编队前补能',
    'formation_charge_complete': '编队补能完成',
    'formation_assembly_goal': '驶向编队集合点',
    'formation_assembly_arrival': '到达集合槽位',
    'formation_assembled': '纵列集合完成',
    'formation_stage': '切换编队阶段',
    'formation_stage_complete': '三车队形确认',
    'formation_complete': '编队任务完成',
}
ROUTE_TITLES = {'corridor': '主通道', 'bypass': '南侧通道'}
CANDIDATE_REASONS = {'energy': '返航余量不足', 'route_assigned': '已有首轮路线', 'charging': '充电中'}


@dataclass(frozen=True)
class Task:
    station: str
    dwell: float = 1.5
    charge: bool = False

    @property
    def side(self):
        return HOME_SIDES.get(self.station, self.station[0])

    @property
    def pose(self):
        return HOMES[self.station] if self.station in HOMES else STATIONS[self.station]


@dataclass
class Robot:
    name: str
    side: str
    queue: list[Task]
    battery: Battery
    position: tuple[float, float] | None = None
    position_received_at: float | None = None
    task: Task | None = None
    phase: str = 'initializing'
    due: float = 0.0
    wait_since: float | None = None
    total_wait: float = 0.0
    route: str | None = None
    navigation_ready: bool = False
    checking_state: bool = False
    distance_remaining: float | None = None
    odometry: tuple[float, float] | None = None


def make_fleet(battery3=27.0):
    if not 0.0 <= battery3 <= 100.0:
        raise ValueError('battery3 must be between 0 and 100 percent.')
    initial_battery = {'robot1': 85.0, 'robot2': 82.0, 'robot3': battery3}
    return [Robot(name, side, [], Battery(initial_battery[name])) for name, side in HOME_SIDES.items()]


def initial_routes(e2_dwell=4.0):
    return [
        [Task('E4', 7.0), Task('E5'), Task('W4', 3.0)],
        [Task('W1'), Task('W2')],
        [Task('E1', 22.0), Task('E2', e2_dwell), Task('W3')],
    ]


class Dispatcher(Node):
    def __init__(self):
        super().__init__('inspection_dispatcher')
        self.world_localization = self.declare_parameter('world_localization', False).value
        self.auto_shutdown = self.declare_parameter('auto_shutdown', False).value
        self.shutdown_delay = self.declare_parameter('shutdown_delay', 5.0).value
        self.shutdown_complete = Future()
        self.formation_enabled = self.declare_parameter('formation', False).value
        self.formation_map = self.declare_parameter('formation_map', '').value
        self.formation = None
        self.inspection_ended_at = None
        self.active_goals = {}
        self.policy = self.declare_parameter('policy', 'dynamic').value
        self.auto_inject = self.declare_parameter('auto_inject', True).value
        self.inject_delay = self.declare_parameter('inject_delay', 0.0).value
        self.start_delay = self.declare_parameter('start_delay', 0.0).value
        self.ready_since = None
        stamp = datetime.now().strftime('%Y%m%d-%H%M%S-%f')
        self.output = Path(self.declare_parameter('output_dir', './inspection_runs').value) / stamp
        self.output.mkdir(parents=True)
        self.robots = make_fleet(self.declare_parameter('battery3', 27.0).value)
        self.routes_to_assign = initial_routes(self.declare_parameter('e2_dwell', 4.0).value)
        self.assignment_interval = self.declare_parameter('assignment_interval', 0.0).value
        self.next_assignment_at = None
        self.allocations = []
        self.battery_pubs = {}
        self.speed_limits = {}
        self.battery_tick_at = None
        self.last_charge_event = None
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
        self.east_return_owner = None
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
        display_map = self.declare_parameter('display_map', '').value
        if display_map:
            self.display_map_publisher = self.create_publisher(
                OccupancyGrid, '/inspection/display_map', static_qos,
            )
            self.display_map_publisher.publish(load_office_display_map(Path(display_map)))
        for robot in self.robots:
            prefix = '/' + robot.name
            self.battery_pubs[robot.name] = self.create_publisher(BatteryState, prefix + '/battery_state', 10)
            if self.formation_enabled:
                self.speed_limits[robot.name] = self.create_publisher(SpeedLimit, prefix + '/speed_limit', 10)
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

    def event(self, event, robot='', station='', detail='', *, display=None):
        record = [round(self.now(), 3), event, robot, station, detail]
        path = self.output / 'events.csv'
        new = not path.exists()
        with path.open('a', newline='') as stream:
            writer = csv.writer(stream)
            if new:
                writer.writerow(['sim_time_s', 'event', 'robot', 'station', 'detail'])
            writer.writerow(record)
        title = EVENT_TITLES.get(event, event)
        note = ROUTE_TITLES.get(detail, detail) if display is None else display
        parts = [f'{record[0]:7.1f} s', title, robot, station, note]
        self.get_logger().info(' | '.join(part for part in parts if part))

    def on_pose(self, robot, message):
        if not self.world_localization:
            self.update_position(robot, message.pose.pose.position)

    def update_position(self, robot, point):
        robot.position = (point.x, point.y)
        robot.position_received_at = self.now()

    def on_odometry(self, robot, message):
        point = message.pose.pose.position
        odometry = (point.x, point.y)
        if robot.odometry is not None and self.started_at is not None and not (self.finished or self.stopped):
            robot.battery.drive(math.dist(robot.odometry, odometry))
        robot.odometry = odometry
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

    def estimate_candidate(self, robot, urgent):
        position, side = robot.position, robot.side
        drive = dwell = 0.0
        if robot.task:
            if robot.phase == 'inspecting':
                dwell = max(0.0, robot.due - self.now())
            else:
                drive = self.travel_seconds(position, side, robot.task)
                dwell = robot.task.dwell
            if robot.task.charge:
                dwell += max(0.0, (TARGET_PERCENT - robot.battery.percent) / CHARGE_PER_SECOND)
            side, position = robot.task.side, robot.task.pose[:2]
        # A routine reassignment goes behind any queued priority inspection.
        if urgent.station != 'E3' and robot.queue and robot.queue[0].station == 'E3':
            priority = robot.queue[0]
            drive += self.travel_seconds(position, side, priority)
            dwell += priority.dwell
            side, position = priority.side, priority.pose[:2]
        drive += self.travel_seconds(position, side, urgent)
        dwell += urgent.dwell
        home_drive = self.travel_seconds(urgent.pose[:2], urgent.side, Task(robot.name, 0.0))
        after_return = robot.battery.forecast(drive + home_drive, dwell)
        reason = None
        if robot.phase == 'charging':
            reason = 'charging'
        elif after_return < RESERVE_PERCENT:
            reason = 'energy'
        return {
            'robot': robot.name, 'estimate_s': drive + dwell,
            'battery_percent': robot.battery.percent, 'after_return_percent': after_return,
            'eligible': reason is None, 'reason': reason,
        }

    def travel_seconds(self, position, side, task):
        if side == task.side:
            return math.dist(position, task.pose[:2]) / DESIGN_SPEED
        near = self.route_seconds(position, side, task, 'corridor')
        far = self.route_seconds(position, side, task, 'bypass')
        wait = max(0.0, self.corridor_due - self.now()) if self.corridor_owner else 0.0
        return min(near + wait, far)

    def route_seconds(self, position, side, task, route):
        entry, exit_point = crossing_segment(side, route)
        return (math.dist(position, entry) + math.dist(entry, exit_point)
                + math.dist(exit_point, task.pose[:2])) / DESIGN_SPEED

    def request_priority(self, request, response):
        if self.started_at is None or self.finished or self.stopped or self.urgent:
            response.success = False
            response.message = 'Request is available once during the running mission.'
            return response
        response.success, response.message = self.assign_priority()
        return response

    def record_allocation(self, kind, selected, tasks, candidates):
        allocation = {
            'kind': kind, 'robot': selected['robot'], 'stations': [task.station for task in tasks],
            'station': tasks[0].station, 'candidates': candidates, 'reserve_percent': RESERVE_PERCENT,
            'sim_time_s': round(self.now(), 1),
        }
        self.allocations.append(allocation)
        comparison = '; '.join(
            f"{row['robot']} ETA={row['estimate_s']:.1f}s SOC={row['battery_percent']:.1f}% "
            f"after_return={row['after_return_percent']:.1f}% reason={row['reason'] or 'eligible'}"
            for row in candidates
        )
        route = ' → '.join(allocation['stations'])
        reserve = f'候选预计时间 / 返航余量（电量门槛 {RESERVE_PERCENT:.0f}%）'
        self.event(f'{kind}_assigned', selected['robot'], tasks[0].station, comparison,
                   display=f'{route} | {reserve}')
        for row in candidates:
            reason = CANDIDATE_REASONS.get(row['reason'], '符合条件')
            result = '接单' if row['robot'] == selected['robot'] else reason
            if row['robot'] == selected['robot'] and row['reason']:
                result += f'（{reason}）'
            self.get_logger().info(
                f"    /{row['robot']}  预计 {row['estimate_s']:5.1f} s  "
                f"当前电量 {row['battery_percent']:5.1f}%  返航余量 {row['after_return_percent']:5.1f}%  {result}"
            )
        return allocation

    def assign_initial_route(self, tasks):
        first = tasks[0]
        candidates = [self.estimate_candidate(robot, first) for robot in self.robots]
        available = []
        for robot, candidate in zip(self.robots, candidates):
            if robot.queue:
                candidate.update(eligible=False, reason='route_assigned')
            else:
                available.append(candidate)
        selected = choose_candidate(available, use_energy=True)
        if selected is None:
            # Reserve the route and let its departure energy check schedule a charge first.
            selected = choose_candidate(available, use_energy=False)
        robot = next(robot for robot in self.robots if robot.name == selected['robot'])
        robot.queue.extend([*tasks, Task(robot.name, 0.0)])
        self.record_allocation('route', selected, tasks, candidates)

    def assign_priority(self):
        priority = Task('E3', 2.0)
        candidates = [self.estimate_candidate(robot, priority) for robot in self.robots]
        selection = choose_candidate(candidates, use_energy=self.policy == 'dynamic')
        if selection is None:
            return False, 'Waiting for a robot with sufficient energy for E3.'
        selected = next(robot for robot in self.robots if robot.name == selection['robot'])
        self.enqueue_next(selected, priority)
        self.urgent = self.now()
        self.priority_decision = self.record_allocation('priority', selection, [priority], candidates)
        return True, f'E3 assigned to {selected.name}'

    def enqueue_next(self, robot, task):
        self.completed.pop(robot.name, None)
        if not robot.queue:
            robot.queue.append(Task(robot.name, 0.0))
        index = 1 if task.station != 'E3' and robot.queue[0].station == 'E3' else 0
        robot.queue.insert(index, task)

    def reconsider_after_charge(self, previous):
        if not previous.queue or previous.queue[0].station in HOMES:
            return
        task = previous.queue[0]
        candidates = [self.estimate_candidate(robot, task) for robot in self.robots]
        selected = choose_candidate(candidates, use_energy=True)
        if selected is None:
            return
        assigned = next(robot for robot in self.robots if robot.name == selected['robot'])
        if assigned is not previous:
            self.enqueue_next(assigned, previous.queue.pop(0))
        self.record_allocation('after_charge', selected, [task], candidates)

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
                if self.stopped:
                    handle.cancel_goal_async()
                    return
                self.active_goals[robot.name] = handle
                handle.get_result_async().add_done_callback(complete)
            except Exception as error:
                self.fail(robot, phase, str(error))

        def complete(result_future):
            self.active_goals.pop(robot.name, None)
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
        count = math.ceil(math.dist(start, end) / 0.10)
        points = [(start[0] + (end[0] - start[0]) * index / count,
                   start[1] + (end[1] - start[1]) * index / count)
                  for index in range(count + 1)]
        self.follow_route(robot, points, 'crossing_' + robot.route, after)

    def formation_speed(self, robot_name, speed):
        message = SpeedLimit(percentage=False, speed_limit=speed)
        message.header.stamp = self.get_clock().now().to_msg()
        self.speed_limits[robot_name].publish(message)

    def follow_route(self, robot, points, phase, after, final_yaw=None):
        path = PathMessage()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        for (x, y), (nx, ny) in zip(points, points[1:]):
            angle = math.atan2(ny - y, nx - x)
            path.poses.append(self.pose(x, y, angle))
        path.poses.append(self.pose(*points[-1], angle if final_yaw is None else final_yaw))
        goal = FollowPath.Goal()
        goal.path = path
        goal.controller_id = 'FollowPath'
        goal.goal_checker_id = 'general_goal_checker'
        self.send(robot, self.follow[robot.name], goal, phase, after)

    def go_to_station(self, robot):
        self.navigate(robot, robot.task.pose, 'going_to_station', self.at_station)

    def at_station(self, robot):
        if robot.task.charge:
            robot.phase = 'charging'
            self.charge_event(robot, 'charge_started')
            return
        robot.phase = 'inspecting'
        robot.due = self.now() + robot.task.dwell
        self.event('at_station', robot.name, robot.task.station, self.pose_detail(robot))
        if robot.task.station == 'E1':
            self.inject_at = self.now() + self.inject_delay

    def charge_event(self, robot, event):
        self.last_charge_event = {'event': event, 'robot': robot.name,
                                  'battery_percent': round(robot.battery.percent, 1)}
        self.event(event, robot.name, robot.name, f'SOC={robot.battery.percent:.1f}%')

    def update_batteries(self):
        now = self.now()
        dt = max(0.0, now - self.battery_tick_at) if self.battery_tick_at is not None else 0.0
        self.battery_tick_at = now
        for robot in self.robots:
            charging = robot.phase == 'charging'
            on_dock = robot.phase in ('formation_charging', 'formation_charged')
            robot.battery.step(dt, charging or on_dock)
            if charging and robot.battery.percent >= TARGET_PERCENT:
                robot.battery.charge_count += 1
                self.charge_event(robot, 'charge_complete')
                robot.task, robot.phase = None, 'idle'
                self.reconsider_after_charge(robot)

    def needs_charge(self, robot, task):
        if task.station in HOMES or robot.battery.percent >= TARGET_PERCENT:
            return False
        drive = self.travel_seconds(robot.position, robot.side, task)
        drive += self.travel_seconds(task.pose[:2], task.side, Task(robot.name, 0.0))
        return robot.battery.forecast(drive, task.dwell) < RESERVE_PERCENT

    def publish_batteries(self):
        for robot in self.robots:
            msg = BatteryState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = f'{robot.name}/base_link'
            msg.present = True
            msg.percentage = robot.battery.percent / 100.0
            msg.power_supply_status = (
                BatteryState.POWER_SUPPLY_STATUS_CHARGING if robot.phase in ('charging', 'formation_charging')
                else BatteryState.POWER_SUPPLY_STATUS_FULL if robot.phase == 'formation_charged'
                else BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
            )
            self.battery_pubs[robot.name].publish(msg)

    def finish_station(self, robot):
        name = robot.task.station
        if name in HOMES and robot.queue:
            self.event('home_reached_with_pending_work', robot.name, name)
        else:
            self.completed[name] = {'robot': robot.name, 'time_s': round(self.now(), 3)}
            self.event('station_complete' if name in STATIONS else 'returned_home', robot.name, name)
        if name == 'E3':
            self.urgent_completed = self.now()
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
            approach = math.dist(robot.position, start) / DESIGN_SPEED
            self.corridor_due = self.now() + approach + math.dist(start, end) / DESIGN_SPEED + 3.0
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

    def east_approach_clear(self, robot):
        if robot.side != 'E' or robot.position is None or robot.position_received_at is None:
            return False
        if self.now() - robot.position_received_at > 1.0:
            return False
        x, y = robot.position
        clear_x, clear_y, direction = EAST_RETURN_CLEARANCE[robot.name]
        return x >= clear_x and (y - clear_y) * direction >= 0.0

    def choose_routes(self):
        if self.east_return_owner is not None and self.east_approach_clear(self.east_return_owner):
            cleared = self.east_return_owner
            self.east_return_owner = None
            self.event('east_approach_released', cleared.name, cleared.name, self.pose_detail(cleared))

        waiting = sorted(
            (robot for robot in self.robots
             if robot.phase in ('waiting_for_route', 'waiting_for_corridor', 'waiting_for_handoff')),
            key=lambda robot: robot.wait_since,
        )
        for robot in waiting:
            if robot.name in EAST_RETURN_CLEARANCE and robot.task.station == robot.name and robot.side == 'W':
                if self.east_return_owner is not None or self.corridor_owner is not None:
                    if robot.phase != 'waiting_for_handoff':
                        robot.phase = 'waiting_for_handoff'
                        owner = self.east_return_owner
                        blocker = owner.name if owner is not None else self.corridor_owner
                        self.event('waiting_for_handoff', robot.name, robot.task.station, f'等待 {blocker}')
                    continue
                self.east_return_owner = robot
                self.event('east_approach_reserved', robot.name, robot.task.station)
                self.begin_crossing(robot, 'corridor')
                continue

            bypass_clear = not any(other.route == 'bypass' for other in self.robots)
            if robot.task.station == 'W4':
                if bypass_clear:
                    self.begin_crossing(robot, 'bypass')
                continue
            if self.corridor_owner is None:
                self.begin_crossing(robot, 'corridor')
                continue
            remaining = max(0.0, self.corridor_due - self.now())
            bay = BAYS[robot.side][robot.name][:2]
            bypass_detour = (
                self.route_seconds(bay, robot.side, robot.task, 'bypass')
                - self.route_seconds(bay, robot.side, robot.task, 'corridor')
            )
            use_bypass = bypass_clear and remaining > bypass_detour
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
            for handle in self.active_goals.values():
                handle.cancel_goal_async()
            station = robot.task.station if robot.task else ''
            self.event('mission_stopped', robot.name, station,
                       f'{phase}: {detail}; {self.pose_detail(robot)}')
            self.write_summary(False)

    def write_summary(self, success):
        self.ended_at = self.now()
        summary = {
            'success': success, 'policy': self.policy, 'completed': self.completed,
            'crossings': self.crossings, 'corridor_overlap_observed': self.overlap_observed,
            'priority_decision': self.priority_decision, 'allocations': self.allocations,
            'battery': {
                r.name: {'final_percent': round(r.battery.percent, 1), 'charges': r.battery.charge_count,
                         'distance_m': round(r.battery.distance_m, 2)} for r in self.robots
            },
            'wait_seconds': {r.name: round(r.total_wait, 2) for r in self.robots},
            'makespan_seconds': round((self.inspection_ended_at or self.ended_at) - self.started_at, 2),
            'total_seconds': round(self.ended_at - self.started_at, 2),
            'priority_response_seconds': (
                round(self.urgent_completed - self.urgent, 2) if self.urgent_completed is not None else None
            ),
        }
        if self.formation:
            summary['formation'] = self.formation.report()
        (self.output / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
        visited = sum(station in STATIONS for station in self.completed)
        returned = sum(name in self.completed for name in HOMES)
        self.get_logger().info(
            f"结果 | 巡检 {visited}/{len(STATIONS)} | 归位 {returned}/{len(HOMES)} | "
            f"任务用时 {summary['makespan_seconds']:.1f} s | {self.output / 'summary.json'}"
        )
        for name, battery in summary['battery'].items():
            self.get_logger().info(
                f"    /{name}  最终电量 {battery['final_percent']:.1f}%  "
                f"行驶 {battery['distance_m']:.2f} m  补能 {battery['charges']} 次"
            )
        if self.formation:
            self.get_logger().info(
                f"编队结果 | {len(summary['formation']['stages'])}/{summary['formation']['planned_stages']} 阶段 | "
                f"{summary['formation']['seconds']:.1f} s | 全流程 {summary['total_seconds']:.1f} s"
            )
        if self.auto_shutdown:
            delay = max(0.1, self.shutdown_delay) if success else 0.1
            self.get_logger().info(f'Results saved. Closing simulation in {delay:g} s.')
            self.create_timer(delay, lambda: self.shutdown_complete.set_result(None),
                              clock=Clock(clock_type=ClockType.STEADY_TIME))

    def update_display(self):
        elapsed = (self.ended_at or self.now()) - self.started_at if self.started_at is not None else 0.0
        status = {
            'policy': self.policy, 'corridor': self.corridor_owner,
            'east_return': self.east_return_owner.name if self.east_return_owner else None,
            'ready': self.started_at is not None, 'finished': self.finished, 'stopped': self.stopped,
            'start_in_seconds': (round(max(0.0, self.ready_since + self.start_delay - self.now()), 1)
                                 if self.ready_since is not None and self.started_at is None else None),
            'elapsed_seconds': round(elapsed, 1), 'completed': sorted(self.completed),
            'priority': self.priority_decision, 'traffic_decision': self.traffic_decision,
            'allocations': self.allocations, 'planning': self.next_assignment_at is not None and self.started_at is None,
            'formation_label': self.formation.label if self.formation else None,
            'formation_targets': self.formation.targets if self.formation else {},
            'charge_event': self.last_charge_event,
            'priority_response_seconds': (
                round(self.urgent_completed - self.urgent, 1) if self.urgent_completed is not None else None
            ),
            'robots': {
                robot.name: {
                    'phase': robot.phase, 'task': robot.task.station if robot.task else None,
                    'charge_task': bool(robot.task and robot.task.charge),
                    'battery_percent': round(robot.battery.percent, 1),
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
        self.publish_batteries()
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
            if self.next_assignment_at is not None and now < self.next_assignment_at:
                return
            while self.routes_to_assign:
                self.assign_initial_route(self.routes_to_assign.pop(0))
                if self.assignment_interval > 0.0:
                    self.next_assignment_at = now + self.assignment_interval
                    return
            self.started_at = now
            self.event('mission_started', detail=str(self.output))
            for robot in self.robots:
                robot.phase = 'idle'
        self.update_batteries()
        if self.formation:
            self.formation.tick()
            return
        corridor_count = sum(bool(r.position and inside_corridor(r.position)) for r in self.robots)
        if corridor_count >= 2 and not self.overlap_observed:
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
                next_task = robot.queue[0]
                if self.needs_charge(robot, next_task):
                    robot.task = Task(robot.name, 0.0, charge=True)
                    self.charge_event(robot, 'charge_dispatched')
                else:
                    robot.task = robot.queue.pop(0)
                    self.event('task_dispatched', robot.name, robot.task.station)
                if robot.side == robot.task.side:
                    self.go_to_station(robot)
                elif robot.task.station == 'W4':
                    # E5 is near the south entrance. Reserve it before leaving that room.
                    self.ready_to_cross(robot)
                else:
                    self.navigate(robot, BAYS[robot.side][robot.name], 'going_to_bay', self.ready_to_cross)
        self.choose_routes()
        if not any(r.task or r.queue for r in self.robots) and self.urgent:
            self.inspection_ended_at = self.now()
            self.event('mission_complete')
            if self.formation_enabled and not self.overlap_observed:
                try:
                    self.formation = Formation(self)
                except (OSError, ValueError) as error:
                    self.fail(self.robots[0], 'formation_setup', str(error))
            else:
                self.finished = True
                self.write_summary(not self.overlap_observed)

    def finish_formation(self):
        self.finished = True
        self.event('formation_complete')
        self.write_summary(True)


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
