"""Post-inspection terrain-dependent formation around the Office work area.

Leader-relative offsets follow the WheelTec follower convention. The gradual
slot transitions use the smoothstep interpolation in the topology controller.
"""

import math
from bisect import bisect_right
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from dual_inspection.assembly_path import AssemblyMap
from dual_inspection.energy import IDLE_PER_SECOND, MOTION_PER_METRE, TARGET_PERCENT

LEADER = 'robot2'
ORDER = (LEADER, 'robot1', 'robot3')
LANE_Y = -3.98
STAGING_X = 12.3
STOP_PERCENT = 2.0
COLUMN = ((0.0, 0.0), (-1.25, 0.0), (-2.50, 0.0))
WEDGE = ((0.0, 0.0), (-1.10, 0.61), (-1.10, -0.61))
ROW = ((0.0, 0.0), (0.0, 0.74), (0.0, -0.74))


def slot(x, y, offset, heading=0.0):
    forward, lateral = offset
    return (x + forward * math.cos(heading) - lateral * math.sin(heading),
            y + forward * math.sin(heading) + lateral * math.cos(heading))


@dataclass(frozen=True)
class Stage:
    name: str
    label: str
    section: str
    end: tuple[float, float]
    offsets: tuple[tuple[float, float], ...]
    pace: float = 0.36


STAGES = (
    Stage('纵列出发', 'Column', '北侧入口', (16.30, -3.50), COLUMN),
    Stage('三角展开', 'Triangle: forming', '北侧开阔区', (17.55, -3.50), WEDGE, 0.26),
    Stage('保持三角', 'Triangle: holding', '北侧开阔区', (19.95, -3.50), WEDGE, 0.19),
    Stage('收回纵列', 'Column', '东向转弯前', (21.65, -3.56), COLUMN),
    Stage('纵列绕行回到起点', 'Column: loop', '东侧连通区、南侧走廊和西侧回程',
          (STAGING_X, LANE_Y), COLUMN),
    Stage('横列收队', 'Line abreast: finish', '北侧终点开阔段', (14.36, -3.50), ROW, 0.24),
)


def rounded(points):
    yield points[0]
    for before, point, after in zip(points, points[1:], points[2:]):
        margin = min(0.48, math.dist(before, point) / 3, math.dist(point, after) / 3)
        foot = []
        for neighbor in (before, after):
            ratio = margin / math.dist(neighbor, point)
            foot.append(tuple(p + ratio * (q - p) for p, q in zip(point, neighbor)))
        start, end = foot
        for i in range(9):
            t = i / 8
            yield tuple((1 - t) ** 2 * a + 2 * t * (1 - t) * b + t * t * c
                        for a, b, c in zip(start, point, end))
    yield points[-1]


STAGING = (STAGING_X, LANE_Y)
APPROACH = ((STAGING_X + COLUMN[-1][0], LANE_Y), STAGING, *(stage.end for stage in STAGES[:4]))
LOOP = tuple(rounded((
    APPROACH[-1], (21.65, -5.24), (18.77, -5.24), (18.77, -11.24),
    (7.79, -11.24), (7.79, -5.82), (9.41, -5.82), (9.41, LANE_Y), STAGING,
)))
ROUTE = (*APPROACH, *LOOP[1:], (12.90, -3.50), STAGES[-1].end)


def distances(points):
    lengths = [0.0]
    for a, b in zip(points, points[1:]):
        lengths.append(lengths[-1] + math.dist(a, b))
    return lengths


LENGTHS = distances(ROUTE)
STAGE_START = LENGTHS[1]
STAGE_ENDS = (*LENGTHS[2:len(APPROACH)], LENGTHS[-3], LENGTHS[-1])


def route_pose(progress):
    i = min(len(ROUTE) - 2, max(0, bisect_right(LENGTHS, progress) - 1))
    start, end = ROUTE[i:i + 2]
    yaw = math.atan2(end[1] - start[1], end[0] - start[0])
    x, y = slot(*start, (progress - LENGTHS[i], 0.0), yaw)
    return x, y, yaw


def stage_paths(index):
    start = STAGE_ENDS[index - 1] if index else STAGE_START
    finish = STAGE_ENDS[index]
    initial = STAGES[index - 1].offsets if index else COLUMN
    final = STAGES[index].offsets
    count = math.ceil((finish - start) / 0.06)
    paths = {name: [] for name in ORDER}
    for step in range(count + 1):
        alpha = step / count
        progress = start + alpha * (finish - start)
        blend = alpha
        if final == ROW:
            blend = max(0.0, (progress - LENGTHS[-2]) / (finish - LENGTHS[-2]))
        blend = blend * blend * (3.0 - 2.0 * blend)
        for name, old, new in zip(ORDER, initial, final):
            forward, lateral = (a + blend * (b - a) for a, b in zip(old, new))
            x, y, yaw = route_pose(progress + forward)
            paths[name].append(slot(x, y, (0.0, lateral), yaw))
    return paths


class RouteTrack:
    def __init__(self, points):
        self.points = np.asarray(points)
        self.length = distances(points)
        self.fraction = np.linspace(0.0, 1.0, len(points))
        self.index = 0

    def update(self, position):
        # Restrict the projection to the current piece of the route. On the
        # loop the return path can be next to the path already traversed.
        start = max(0, bisect_right(self.length, self.length[self.index] - 0.25) - 1)
        end = bisect_right(self.length, self.length[self.index] + 1.25)
        nearest = start + int(np.argmin(np.linalg.norm(self.points[start:end] - position, axis=1)))
        self.index = max(self.index, nearest)
        return float(self.fraction[nearest])

    def at(self, fraction):
        return tuple(float(np.interp(fraction, self.fraction, axis)) for axis in self.points.T)

    def travel(self, start, end):
        return float(np.interp(end, self.fraction, self.length) -
                     np.interp(start, self.fraction, self.length))

    def remaining_with_margin(self):
        start = max(0, bisect_right(self.length, self.length[self.index] - 0.45) - 1)
        return self.points[start:]


class Formation:
    """Reserve assembly paths and synchronize moving slots from measured poses."""

    def __init__(self, dispatcher):
        self.node = dispatcher
        self.started_at = dispatcher.now()
        self.phase = 'charging'
        self.label = 'Formation: charging'
        self.stage_index = 0
        self.arrived = set()
        self.stage_reports = []
        self.min_spacing = math.inf
        self.assembly_closest = None
        self.targets = {}
        self.robots = {robot.name: robot for robot in dispatcher.robots}
        self.waiting = ['robot3', 'robot2', 'robot1']
        self.assembling = {}
        self.max_parallel_assembly = 0
        self.peak_tracking_error = 0.0
        self.in_shape_seconds = 0.0
        self.tracking_at = self.started_at
        self.assembly = AssemblyMap(Path(dispatcher.formation_map))
        self.paths = [stage_paths(index) for index in range(len(STAGES))]
        for stage, paths in zip(STAGES, self.paths):
            if any(self.assembly.minimum_clearance(path) < 0.24 for path in paths.values()):
                raise ValueError(f'{stage.section}净空不足，无法执行{stage.name}')
        for robot in dispatcher.robots:
            robot.phase = 'formation_charging'
            self.node.event('formation_charging', robot.name, detail=f'SOC={robot.battery.percent:.1f}%')

    def tick(self):
        positions = [self.robots[name].position for name in ORDER]
        if self.phase in ('assembling', 'moving') and all(positions):
            for name in ORDER:
                robot = self.robots[name]
                if robot.battery.percent <= STOP_PERCENT:
                    self.node.fail(robot, self.phase,
                                   f'电量低于编队停车阈值（SOC={robot.battery.percent:.1f}%），全队停车')
                    return
            separation, first, second = min(
                (math.dist(a, b), ORDER[i], ORDER[j])
                for i, a in enumerate(positions) for j, b in enumerate(positions) if i < j
            )
            if self.phase == 'moving':
                self.min_spacing = min(self.min_spacing, separation)
            elif self.assembly_closest is None or separation < self.assembly_closest['distance_m']:
                self.assembly_closest = {'distance_m': round(separation, 3), 'pair': [first, second]}
            if separation < 0.56:
                self.node.fail(self.robots[first], self.phase,
                               f'与 {second} 间距仅 {separation:.2f} m，取消编队动作')
                return
        if self.phase == 'charging':
            for robot in self.robots.values():
                if robot.phase == 'formation_charging' and robot.battery.percent >= TARGET_PERCENT:
                    robot.phase = 'formation_charged'
                    robot.battery.charge_count += 1
                    self.node.event('formation_charge_complete', robot.name, detail=f'SOC={robot.battery.percent:.1f}%')
            if all(r.phase == 'formation_charged' for r in self.robots.values()):
                self.phase = 'assembling'
                self.label = 'Formation: assembling'
                self.targets = {name: slot(*STAGING, offset) for name, offset in zip(ORDER, COLUMN)}
                self.admit_assembly()
        elif self.phase == 'assembling':
            self.admit_assembly()
        elif self.phase == 'moving':
            self.track_slots()

    def admit_assembly(self):
        if not self.waiting and not self.assembling:
            self.node.event('formation_assembled', detail='robot2 领航，robot1、robot3 跟随')
            self.dispatch_stage()
            return
        reserved = []
        for name, track in self.assembling.items():
            track.update(self.robots[name].position)
            reserved.append(cKDTree(track.remaining_with_margin()))
        errors = {}
        for name in self.waiting[:]:
            robot = self.robots[name]
            target = self.targets[name]
            parked = [other.position for other in self.robots.values()
                      if other is not robot and other.name not in self.assembling]
            try:
                path = self.assembly.plan(robot.position, target, parked)
            except ValueError as error:
                errors[name] = str(error)
                continue
            if any(tree.query(path)[0].min() < 0.88 for tree in reserved):
                continue
            track = RouteTrack(path)
            if not self.check_budget(robot, track.length[-1]):
                return
            self.assembling[name] = track
            self.waiting.remove(name)
            reserved.append(cKDTree(path))
            self.max_parallel_assembly = max(self.max_parallel_assembly, len(self.assembling))
            self.node.event('formation_assembly_goal', name,
                            detail=f'{target[0]:.2f}, {target[1]:.2f} | 同时通行 {len(self.assembling)} 车')
            self.node.follow_route(robot, path, 'formation_assembly', self.arrival_at_staging, final_yaw=0.0)
        if self.waiting and not self.assembling:
            name = self.waiting[0]
            self.node.fail(self.robots[name], 'formation_assembly', errors[name])

    def arrival_at_staging(self, robot):
        self.assembling.pop(robot.name)
        robot.phase = 'formation_staged'
        self.node.event('formation_assembly_arrival', robot.name)

    def check_budget(self, robot, assembly_metres=0.0):
        remaining = self.paths[self.stage_index:]
        metres = assembly_metres + sum(distances(paths[robot.name])[-1] for paths in remaining)
        seconds = assembly_metres / 0.30 + sum(
            (STAGE_ENDS[i] - (STAGE_ENDS[i - 1] if i else STAGE_START)) / STAGES[i].pace + 5.0
            for i in range(self.stage_index, len(STAGES))
        )
        minimum = STOP_PERCENT + 1.035 * metres * MOTION_PER_METRE + seconds * IDLE_PER_SECOND
        if robot.battery.percent >= minimum:
            return True
        self.node.fail(robot, 'formation_energy',
                       f'剩余电量 {robot.battery.percent:.1f}%，需至少 {minimum:.1f}%')
        return False

    def dispatch_stage(self):
        self.phase = 'moving'
        stage = STAGES[self.stage_index]
        paths = self.paths[self.stage_index]
        self.tracks = {name: RouteTrack(path) for name, path in paths.items()}
        self.targets = {name: path[0] for name, path in paths.items()}
        self.peak_tracking_error = 0.0
        self.in_shape_seconds = 0.0
        self.tracking_at = self.node.now()
        self.arrived.clear()
        self.label = stage.label
        self.node.event('formation_stage', detail=f'{stage.name} | {stage.section} | robot2 领航')
        self.track_slots()
        for name in ORDER:
            self.node.follow_route(self.robots[name], paths[name], 'formation_tracking',
                                   self.on_stage_arrival, final_yaw=0.0 if stage.offsets == ROW else None)

    def track_slots(self):
        progress = {name: (1.0 if name in self.arrived else track.update(self.robots[name].position))
                    for name, track in self.tracks.items()}
        reference = progress[LEADER]
        self.targets = {name: track.at(reference) for name, track in self.tracks.items()}
        leader_track = self.tracks[LEADER]
        leader_position = self.robots[LEADER].position
        leader_slot = self.targets[LEADER]
        error = max(
            math.dist(self.robots[name].position,
                      (target[0] + leader_position[0] - leader_slot[0],
                       target[1] + leader_position[1] - leader_slot[1]))
            for name, target in self.targets.items()
        )
        now = self.node.now()
        if error <= 0.30:
            self.in_shape_seconds += now - self.tracking_at
        self.tracking_at = now
        self.peak_tracking_error = max(self.peak_tracking_error, error)
        pace = STAGES[self.stage_index].pace
        amplitude = min(0.25, 0.45 / leader_track.length[-1])
        for name, track in self.tracks.items():
            if name in self.arrived:
                continue
            own = progress[name]
            lo, hi = max(0.0, own - amplitude), min(1.0, own + amplitude)
            nominal = pace * track.travel(lo, hi) / (leader_track.length[-1] * (hi - lo))
            if name == LEADER:
                # Let the tail catch up if its controller is slowed by a curve or obstacle.
                lag = leader_track.travel(min(progress.values()), reference)
                correction = -0.65 * max(0.0, lag - 0.17)
            else:
                correction = 0.95 * track.travel(own, reference)
            self.node.formation_speed(name, min(0.54, max(0.08, nominal + correction)))

    def on_stage_arrival(self, robot):
        self.arrived.add(robot.name)
        if len(self.arrived) != len(ORDER):
            return
        stage = STAGES[self.stage_index]
        poses = {name: self.robots[name].position for name in ORDER}
        leader_x, leader_y = poses[LEADER]
        targets = {name: track.at(1.0) for name, track in self.tracks.items()}
        target_leader = targets[LEADER]
        errors = {name: round(math.dist(poses[name], (
            leader_x + target[0] - target_leader[0], leader_y + target[1] - target_leader[1],
        )), 3) for name, target in targets.items()}
        self.stage_reports.append({
            'stage': stage.name, 'terrain': stage.section, 'positions': poses, 'slot_error_m': errors,
            'peak_moving_slot_error_m': round(self.peak_tracking_error, 3),
            'seconds_within_30cm': round(self.in_shape_seconds, 2),
            'battery_percent': {name: round(self.robots[name].battery.percent, 1) for name in ORDER},
            'time_s': round(self.node.now() - self.started_at, 2),
        })
        if max(errors.values()) > 0.35:
            self.node.fail(robot, 'formation_tracking', f'{stage.name} 队形误差超限: {errors}')
            return
        self.node.event('formation_stage_complete', detail=f'{stage.name} | 最大槽位误差 {max(errors.values()):.2f} m')
        self.stage_index += 1
        if self.stage_index == len(STAGES):
            self.phase = 'done'
            self.label = 'Line abreast: complete'
            self.targets = targets
            for name in ORDER:
                self.node.formation_speed(name, 0.0)
            self.node.finish_formation()
        else:
            self.dispatch_stage()

    def report(self):
        return {
            'success': self.phase == 'done',
            'leader': LEADER,
            'planned_stages': len(STAGES),
            'leader_loop_length_m': round(STAGE_ENDS[-2] - STAGE_START, 2),
            'final_shape': '横列' if self.phase == 'done' else None,
            'max_parallel_assembly': self.max_parallel_assembly,
            'stages': self.stage_reports,
            'seconds': round(self.node.now() - self.started_at, 2),
            'minimum_spacing_m': round(self.min_spacing, 3) if math.isfinite(self.min_spacing) else None,
            'assembly_closest_pair': self.assembly_closest,
        }
