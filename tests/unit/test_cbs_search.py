"""CBS 行为回归，使用纯 Python 网格，不需要 Open3D。"""
from math import dist
import random
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from algorithms import cbs_pathplan as cbs
from Controller.single_control import PathFollower


class Grid:
    def __init__(self, width, height, walls=()):
        self.width, self.height = width, height
        self.walls = set(walls)

    def is_grid_occupied(self, x, y):
        return (x, y) in self.walls

    def world_to_grid(self, x, y):
        return int(x), int(y)

    def grid_to_world(self, x, y):
        return x, y


def legal_step(grid, src, dst, tick, vertices, edges):
    x, y = src
    a, b = dst
    return (0 <= a < grid.width and 0 <= b < grid.height
            and max(abs(a-x), abs(b-y)) <= 1
            and not {(a, b), (x, b), (a, y)}.intersection(grid.walls)
            and (x, y, a, b, tick) not in edges
            and not any((i, j) == dst and lo <= tick+1 <= hi
                        for i, j, lo, hi in vertices))


def reachable(grid, start, goal, vertices, edges, horizon):
    """逐拍枚举可达集作为独立对照，允许原地等待。"""
    states = {start}
    for t in range(horizon):
        states = {(x+dx, y+dy) for x, y in states
                  for dx in (-1, 0, 1) for dy in (-1, 0, 1)
                  if legal_step(grid, (x, y), (x+dx, y+dy), t, vertices, edges)}
    return goal in states


class SearchTest(unittest.TestCase):
    def test_metric_grid_and_padded_layer_agree_at_edges_and_corners(self):
        rng = random.Random(820)
        cells = [(x, y) for x in range(7) for y in range(5)]
        for _ in range(50):
            grid = Grid(7, 5, set(rng.sample(cells[1:-1], 8)))
            padded = bytes(int(x < 0 or y < 0 or x >= 7 or y >= 5 or (x, y) in grid.walls)
                           for x in range(-1, 8) for y in range(-1, 6))
            layer = SimpleNamespace(width=7, height=5, _bordered=padded)
            costs = []
            for source in (grid, layer):
                path = cbs._a_star_cells((0, 0), (6, 4), source, metric=True)
                if path:
                    self.assertEqual((path[0], path[-1]), ((0, 0), (6, 4)))
                    for a, b in zip(path, path[1:]):
                        self.assertTrue(legal_step(grid, a, b, 0, [], []))
                costs.append(sum(map(dist, path, path[1:])) if path else None)
            self.assertEqual(*costs)

    def test_wait_at_start(self):
        path = cbs._a_star_on_grid((0, 0), (2, 0), Grid(3, 1), [(1, 0, 1, 1)])
        self.assertEqual(path, [(0, 0), (0, 0), (1, 0), (2, 0)])

    def test_wait_for_edge_and_overlapping_blocks(self):
        path = cbs._a_star_on_grid((0, 0), (1, 0), Grid(2, 1),
                                   [(1, 0, 1, 2), (1, 0, 2, 3)], [(0, 0, 1, 0, 3)])
        self.assertEqual(path, [(0, 0)] * 5 + [(1, 0)])

    def test_must_leave_then_return(self):
        path = cbs._a_star_on_grid((0, 0), (0, 0), Grid(2, 1), [(0, 0, 1, 1)])
        self.assertEqual(path, [(0, 0), (1, 0), (0, 0)])

    def test_permanent_block(self):
        self.assertIsNone(cbs._a_star_on_grid((0, 0), (1, 0), Grid(2, 1),
                                              [(1, 0, 5, cbs._INF_T)]))

    def test_exchange(self):
        paths = [[(0, 0), (1, 0)], [(1, 0), (0, 0)]]
        self.assertEqual(cbs._find_conflict(paths), ("edge", 0, 1, (0, 0), (1, 0), 0))

    def test_gate(self):
        grid = Grid(21, 21, [(10, y) for y in range(21) if y != 10])
        pairs = [((0, y), (20, y)) for y in range(7, 13)]
        plans = cbs.cbs_plan_schedules(pairs, grid, time_limit_ms=1000, tick_seconds=0.25)
        self.assertEqual(len(plans), 6)
        paths = []
        for (points, times), (start, goal) in zip(plans, pairs):
            path = [tuple(p[:2]) for p in points]
            self.assertEqual((path[0], path[-1]), (start, goal))
            self.assertEqual(times, [0.25*i for i in range(len(path))])
            for t, (a, b) in enumerate(zip(path, path[1:])):
                self.assertTrue(legal_step(grid, a, b, t, [], []))
            paths.append(path)
        self.assertIsNone(cbs._find_conflict(paths))

    def test_follower_respects_wait(self):
        drone = Mock(position=(0, 0, 0), max_speed=10)
        follower = PathFollower(drone)
        follower.set_path([(0, 0), (0, 0), (5, 0)], 10, times=[0, 1, 2])
        for t in (10, 10.2, 10.99):
            self.assertTrue(follower.update(t))
            drone.set_velocity.assert_called_with([0, 0, 0])
        follower.update(11)
        drone.set_velocity.assert_called_with([5, 0, 0])

    def test_against_exhaustive_search(self):
        rng = random.Random(42)
        start, goal = (0, 0), (3, 3)
        cells = [(x, y) for x in range(4) for y in range(4)]
        for case in range(200):
            grid = Grid(4, 4, set(rng.sample(cells, 4)) - {start, goal})
            vertices = [(*rng.choice(cells), t, t+rng.randrange(3))
                        for t in range(1, 7)]
            edges = [(0, 0, 1, 1, rng.randrange(3)), (2, 2, 3, 3, rng.randrange(6))]
            path = cbs._a_star_on_grid(start, goal, grid, vertices, edges,
                                       horizon=8, time_limit_s=1)
            self.assertEqual(bool(path), reachable(grid, start, goal, vertices, edges, 8), case)
            if path:
                self.assertEqual((path[0], path[-1]), (start, goal))
                self.assertLessEqual(len(path), 9)
                for t, (a, b) in enumerate(zip(path, path[1:])):
                    self.assertTrue(legal_step(grid, a, b, t, vertices, edges), case)
                self.assertFalse(any((x, y) == goal and hi >= len(path)-1
                                     for x, y, _, hi in vertices))
