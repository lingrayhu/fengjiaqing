"""Exercise the actual scheduling loop with simulated Action callbacks, without DDS."""

import math
import unittest

from dual_inspection.dispatcher import Dispatcher, Task, initial_routes, make_fleet
from dual_inspection.energy import Battery, RESERVE_PERCENT, TARGET_PERCENT, choose_candidate
from dual_inspection.office import HOMES, STATIONS, crossing_segment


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
        self.battery_tick_at = None
        self.inject_at = None
        self.urgent_completed = None
        self.corridor_owner = None
        self.east_return_owner = None
        self.corridor_due = 0.0
        self.completed = {}
        self.crossings = []
        self.stopped = False
        self.finished = False
        self.overlap_observed = False
        self.events = []
        self.allocations = []
        for route in initial_routes():
            self.assign_initial_route(route)
        self.pending = []
        self.success = None

    def now(self):
        return self.time

    def get_logger(self):
        return self

    def info(self, _message):
        pass

    def event(self, event, robot='', station='', detail='', *, display=None):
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
        while not self.finished and not self.stopped and self.now() < 280.0:
            for callback in list(self.pending):
                due, robot, position, after = callback
                if due <= self.now():
                    self.pending.remove(callback)
                    robot.battery.drive(math.dist(robot.position, position))
                    robot.position = position
                    robot.position_received_at = self.now()
                    after(robot)
            self.tick()
            self.time += 0.20


class MissionTest(unittest.TestCase):
    def test_both_policies_finish_all_tasks_without_double_admission(self):
        for policy, assigned in [('dynamic', 'robot2'), ('time_only', 'robot3')]:
            with self.subTest(policy=policy):
                mission = OfflineDispatcher(policy)
                mission.run_mission()
                self.assertTrue(mission.success, mission.events)
                self.assertEqual(set(mission.completed), set(HOMES) | set(STATIONS))
                self.assertEqual(mission.completed['E3']['robot'], assigned)
                first_round = [item for item in mission.allocations if item['kind'] == 'route']
                self.assertEqual({item['robot'] for item in first_round}, set(HOMES))
                self.assertTrue(all(len(item['candidates']) == 3 for item in first_round))
                reconsidered = [item for item in mission.allocations if item['kind'] == 'after_charge']
                self.assertTrue(reconsidered)
                if policy == 'dynamic':
                    reconsidered_pairs = [(item['station'], item['robot']) for item in reconsidered]
                    self.assertIn(('E5', 'robot3'), reconsidered_pairs)
                    self.assertEqual(mission.completed['W4']['robot'], 'robot3')
                    self.assertLess(mission.completed['W4']['time_s'], mission.completed['robot2']['time_s'])
                    departure = next(t for t, event, robot, station, _ in mission.events
                                     if event == 'task_dispatched' and robot == station == 'robot3')
                    self.assertLess(departure, mission.completed['robot2']['time_s'])
                    eastbound_order = [robot for _, event, robot, _, _ in mission.events
                                       if event == 'east_approach_reserved']
                    self.assertEqual(eastbound_order, ['robot3'])
                    third_crossings = [entry for entry in mission.crossings if entry['robot'] == 'robot3']
                    self.assertEqual([entry['destination'] for entry in third_crossings], ['W', 'E'])
                    self.assertEqual(third_crossings[0]['route'], 'bypass')
                holders = {}
                for _, event, robot, _, detail in mission.events:
                    if detail not in ('corridor', 'bypass'):
                        continue
                    if event == 'route_selected':
                        self.assertNotIn(detail, holders)
                        holders[detail] = robot
                    if event == 'crossing_exit':
                        self.assertEqual(holders.pop(detail), robot)
                self.assertFalse(holders)
                self.assertIsNone(mission.corridor_owner)
                third = mission.robots[2]
                self.assertEqual(third.battery.charge_count, 1)
                reasons = next(row for row in mission.priority_decision['candidates'] if row['robot'] == 'robot3')
                self.assertLess(reasons['after_return_percent'], RESERVE_PERCENT)
                sequence = [event for _, event, robot, _, _ in mission.events if robot == 'robot3']
                self.assertLess(sequence.index('charge_dispatched'), sequence.index('charge_complete'))

    def test_route_choice_changes_with_remaining_occupancy(self):
        for remaining, expected in [(2.0, None), (30.0, 'bypass')]:
            with self.subTest(remaining=remaining):
                mission = OfflineDispatcher()
                waiting, owner, _ = mission.robots
                waiting.task = Task('E3')
                waiting.phase = 'waiting_for_route'
                waiting.wait_since = mission.now()
                mission.corridor_owner = owner.name
                mission.corridor_due = mission.now() + remaining
                mission.choose_routes()
                self.assertEqual(waiting.route, expected)
                self.assertEqual(mission.corridor_owner, owner.name)

    def test_eastbound_returns_hold_until_first_robot_clears_approach(self):
        mission = OfflineDispatcher()
        _, second, third = mission.robots
        for robot in (third, second):
            robot.side = 'W'
            robot.task = Task(robot.name)
            mission.ready_to_cross(robot)
            mission.time += 0.2
        mission.choose_routes()
        self.assertEqual(mission.corridor_owner, 'robot3')
        self.assertIs(mission.east_return_owner, third)
        self.assertEqual(second.phase, 'waiting_for_handoff')

        mission.corridor_owner = None
        third.route = None
        third.side = 'E'
        third.phase = 'going_to_station'
        third.position = (19.80, -7.15)
        third.position_received_at = mission.now()
        mission.choose_routes()
        self.assertIsNone(mission.corridor_owner)

        third.position = (20.20, -8.00)
        third.position_received_at = mission.now() - 1.1
        mission.choose_routes()
        self.assertIsNone(mission.corridor_owner)

        third.position_received_at = mission.now()
        mission.choose_routes()
        self.assertEqual(mission.corridor_owner, 'robot2')
        self.assertIs(mission.east_return_owner, second)
        self.assertNotIn('robot3', mission.completed)

    def test_energy_filter_rejects_faster_robot_without_return_reserve(self):
        candidates = [
            {'robot': 'robot1', 'estimate_s': 25.0, 'eligible': True},
            {'robot': 'robot3', 'estimate_s': 12.0, 'eligible': False},
        ]
        self.assertEqual(choose_candidate(candidates, True)['robot'], 'robot1')
        self.assertEqual(choose_candidate(candidates, False)['robot'], 'robot3')
        self.assertIsNone(choose_candidate(candidates[1:], True))
        battery = Battery(25.0)
        self.assertLess(battery.forecast(10.0, 2.0), RESERVE_PERCENT)
        battery.step(60.0, charging=True)
        self.assertEqual(battery.percent, TARGET_PERCENT)

    def test_two_robots_in_corridor_are_detected_with_third_outside(self):
        mission = OfflineDispatcher()
        for robot, x in zip(mission.robots[:2], (12.0, 15.0)):
            robot.position = (x, -6.98)
        mission.tick()
        self.assertTrue(mission.overlap_observed)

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
