"""Plan an assembly route with wall clearance and parked-vehicle exclusions."""

import heapq
import math

import numpy as np
from scipy import ndimage

from dual_inspection.exploration_report import read_grid


class AssemblyMap:
    def __init__(self, path):
        pixels, self.origin, self.resolution = read_grid(path)
        self.clearance = ndimage.distance_transform_edt(pixels == 254) * self.resolution
        rows, cols = np.indices(pixels.shape)
        self.x = self.origin[0] + (cols + 0.5) * self.resolution
        self.y = self.origin[1] + (rows + 0.5) * self.resolution

    def cell(self, point):
        col, row = np.floor((np.asarray(point) - self.origin) / self.resolution).astype(int)
        return int(row), int(col)

    def minimum_clearance(self, points):
        height, width = self.clearance.shape
        return min(
            self.clearance[y, x] if 0 <= y < height and 0 <= x < width else 0.0
            for y, x in map(self.cell, points)
        )

    def plan(self, start, goal, parked):
        allowed = self.clearance >= 0.32
        for x, y in parked:
            allowed &= (self.x - x) ** 2 + (self.y - y) ** 2 >= 0.77 ** 2

        def nearest(point, snap=False):
            index = self.cell(point)
            if 0 <= index[0] < allowed.shape[0] and 0 <= index[1] < allowed.shape[1] and allowed[index]:
                return index
            # The physical starting pose can be just inside the clearance
            # margin. Attach it to a nearby known free point, not across a wall.
            d2 = (self.x - point[0]) ** 2 + (self.y - point[1]) ** 2
            options = np.where(allowed, d2, np.inf)
            choice = np.unravel_index(options.argmin(), allowed.shape)
            if not snap or options[choice] > 0.20 ** 2:
                raise ValueError(f'集合路线端点净空不足：{point}')
            return choice

        def clear_line(a, b):
            count = max(1, math.ceil(math.dist(a, b) * 2))
            return all(allowed[round(a[0] + (b[0] - a[0]) * i / count),
                               round(a[1] + (b[1] - a[1]) * i / count)]
                       for i in range(count + 1))

        start_cell, end_cell = nearest(start, snap=True), nearest(goal)
        path = search(allowed, self.clearance, start_cell, end_cell)
        # Merge grid steps only when the full segment stays inside the same
        # clearance mask. This also keeps the path readable in RViz.
        waypoints = [path[0]]
        for index in range(2, len(path)):
            if not clear_line(waypoints[-1], path[index]):
                waypoints.append(path[index - 1])
        if waypoints[-1] != path[-1]:
            waypoints.append(path[-1])
        points = [start, *((float(self.x[pos]), float(self.y[pos])) for pos in waypoints), goal]
        dense = [points[0]]
        for a, b in zip(points, points[1:]):
            length = math.dist(a, b)
            if length < 0.015 and b != goal:
                continue
            count = max(1, math.ceil(length / 0.07))
            dense.extend((a[0] + (b[0] - a[0]) * i / count, a[1] + (b[1] - a[1]) * i / count)
                         for i in range(1, count + 1))
        return dense


def search(allowed, clearance, start, goal):
    neighbors = [(dy, dx, math.hypot(dy, dx))
                 for dy in (-1, 0, 1) for dx in (-1, 0, 1) if dy or dx]
    visited = {start: 0.0}
    previous = {}
    queue = [(math.dist(start, goal), 0.0, start)]
    height, width = allowed.shape
    while queue:
        _, cost, pos = heapq.heappop(queue)
        if pos == goal:
            path = [pos]
            while path[-1] != start:
                path.append(previous[path[-1]])
            return path[::-1]
        if cost != visited[pos]:
            continue
        y, x = pos
        for dy, dx, length in neighbors:
            iy, ix = y + dy, x + dx
            if not (0 <= iy < height and 0 <= ix < width and allowed[iy, ix]):
                continue
            if dy and dx and not (allowed[y, ix] and allowed[iy, x]):
                continue
            candidate = (iy, ix)
            step = length * (1.0 + max(0.0, 0.46 - clearance[candidate]))
            updated = cost + step
            if updated < visited.get(candidate, math.inf):
                visited[candidate] = updated
                previous[candidate] = pos
                heapq.heappush(queue, (updated + math.dist(candidate, goal), updated, candidate))
    raise ValueError('找不到可绕开停靠车辆的集合路线')
