"""Exercise the actual scheduling loop with simulated Action callbacks, without DDS."""

import math
import unittest

from dual_inspection.dispatcher import Dispatcher, Task, make_fleet
from dual_inspection.office import HOMES, crossing_segment


class OfflineDispatcher(Dispatcher):
    def __init__(self, policy='dynamic'):
        self.policy = policy
        self.auto_inject = True
        self.inject_delay = 0.0
        self.robots = make_fleet()
        for robot in self.robots:
            robot.position = HOMES[robot.name][:2]
            robot.phase = 'idle'
        self.started_at = 1.0
        self.time = 1.0
        self.urgent = None
        self.inject_at = None
        self.urgent_completed = None
        self.corridor_owner = None
        self.corridor_due = 0.0
        self.completed = {}
        self.crossings = []
        self.stopped = False
        self.finished = False
        self.overlap_observed = False
        self.events = []
        self.pending = []
        self.success = None

    def now(self):
        return self.time

    def event(self, event, robot='', station='', detail=''):
        self.events.append((self.now(), event, robot, station, detail))

    def update_display(self):
        pass

    def navigate(self, robot, pose, phase, after):
        robot.phase = phase
        distance = math.dist(robot.position, pose[:2])
        self.pending.append((self.now() + 0.7 + distance / 0.5, robot, pose[:2], after))

    def follow_segment(self, robot, start, end, after):
        robot.phase = 'crossing_' + robot.route
        self.pending.append((self.now() + math.dist(start, end) / 0.55, robot, end, after))

    def write_summary(self, success):
        self.success = success

    def run_mission(self):
        while not self.finished and not self.stopped and self.now() < 180.0:
            for callback in list(self.pending):
                due, robot, position, after = callback
                if due <= self.now():
                    self.pending.remove(callback)
                    robot.position = position
                    after(robot)
            self.tick()
            self.time += 0.20


class MissionTest(unittest.TestCase):
    def test_both_policies_finish_all_tasks_without_double_admission(self):
        for policy, assigned in [('dynamic', 'robot1'), ('fixed', 'robot2')]:
            with self.subTest(policy=policy):
                mission = OfflineDispatcher(policy)
                mission.run_mission()
                self.assertTrue(mission.success, mission.events)
                self.assertEqual(set(mission.completed), {'W1', 'W2', 'W3', 'E1', 'E2', 'E3', 'robot1', 'robot2'})
                self.assertEqual(mission.completed['E3']['robot'], assigned)
                holder = None
                for _, event, robot, _, detail in mission.events:
                    if detail == 'corridor' and event == 'route_selected':
                        self.assertIsNone(holder)
                        holder = robot
                    if detail == 'corridor' and event == 'crossing_exit':
                        self.assertEqual(holder, robot)
                        holder = None
                self.assertIsNone(holder)
                self.assertIsNone(mission.corridor_owner)
                selected_routes = {crossing['route'] for crossing in mission.crossings}
                self.assertEqual('bypass' in selected_routes, policy == 'dynamic')

    def test_route_choice_changes_with_remaining_occupancy(self):
        for remaining, expected in [(2.0, None), (30.0, 'bypass')]:
            with self.subTest(remaining=remaining):
                mission = OfflineDispatcher()
                waiting, owner = mission.robots
                waiting.task = Task('E3')
                waiting.phase = 'waiting_for_route'
                waiting.wait_since = mission.now()
                mission.corridor_owner = owner.name
                mission.corridor_due = mission.now() + remaining
                mission.choose_routes()
                self.assertEqual(waiting.route, expected)
                self.assertEqual(mission.corridor_owner, owner.name)

    def test_exit_callback_keeps_reservation_until_pose_confirms(self):
        mission = OfflineDispatcher()
        robot = mission.robots[0]
        robot.position = crossing_segment('W', 'corridor')[0]
        robot.task = Task('E3')
        robot.route = 'corridor'
        mission.corridor_owner = robot.name
        mission.finish_crossing(robot)
        self.assertEqual(robot.phase, 'confirming_exit')
        self.assertEqual(mission.corridor_owner, robot.name)
        robot.position = crossing_segment('W', 'corridor')[1]
        mission.tick()
        self.assertIsNone(mission.corridor_owner)
        self.assertEqual(robot.side, 'E')


if __name__ == '__main__':
    unittest.main()
