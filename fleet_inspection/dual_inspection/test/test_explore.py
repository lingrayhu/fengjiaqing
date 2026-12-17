import unittest

import numpy as np

from dual_inspection.explore import frontiers


class FrontierTest(unittest.TestCase):
    def setUp(self):
        self.origin = np.array([0.0, 0.0])
        self.resolution = 0.05

    def test_goal_is_on_reachable_side_of_frontier(self):
        grid = np.full((80, 100), 100, dtype=np.int8)
        grid[10:70, 15:52] = 0
        grid[10:70, 52:90] = -1
        choices = frontiers(grid, self.origin, self.resolution, [1.35, 2.0], [])
        self.assertTrue(choices)
        for position, _, _ in choices:
            x, y = (position / self.resolution).astype(int)
            self.assertEqual(grid[y, x], 0)
            self.assertLess(x, 52)

    def test_separate_room_frontier_cannot_be_selected(self):
        grid = np.full((80, 100), 100, dtype=np.int8)
        grid[10:70, 10:36] = 0
        grid[10:70, 48:70] = 0
        grid[10:70, 70:91] = -1
        self.assertEqual(frontiers(grid, self.origin, self.resolution, [1.1, 2.0], []), [])

    def test_closed_grid_has_no_frontier(self):
        grid = np.zeros((80, 100), dtype=np.int8)
        grid[[0, -1], :] = 100
        grid[:, [0, -1]] = 100
        self.assertEqual(frontiers(grid, self.origin, self.resolution, [2.0, 2.0], []), [])
