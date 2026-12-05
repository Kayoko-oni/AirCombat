"""S9c：障碍绕行 / 楼顶防抖 的单元测试（unittest，无 pytest 依赖）。"""
import math
import unittest

from Controller.single_control import move_drone, _AVOID_STATS


class FakeGrid:
    """简单的 2D 网格：按回调判断占用与楼顶高度。"""

    def __init__(self, occupied_fn, roof_fn=lambda x, y: 30.0):
        self._occ = occupied_fn
        self._roof = roof_fn

    def is_occupied(self, x, y):
        return bool(self._occ(float(x), float(y)))

    def get_max_height_at_world(self, x, y):
        return float(self._roof(float(x), float(y)))


class FakeDrone:
    max_speed = 10.0

    def __init__(self, position, velocity=(0.0, 0.0, 0.0)):
        self.position = list(position)
        self.velocity = list(velocity)
        self.destroyed = False

    def is_alive(self):
        return not self.destroyed

    def update_position(self, dt):
        for i in range(3):
            self.position[i] += self.velocity[i] * dt

    def set_velocity(self, v):
        self.velocity = list(v)


def _reset_stats():
    _AVOID_STATS["blocked"] = 0
    _AVOID_STATS["detour"] = 0
    _AVOID_STATS["climb"] = 0


class AvoidDetourTest(unittest.TestCase):
    def test_detour_side_when_front_blocked(self):
        """正前方是楼、左右是空地 → 侧移绕行，不改高度。"""
        _reset_stats()
        # x >= 0.5 且 |y| < 3 视为建筑
        grid = FakeGrid(lambda x, y: x >= 0.5 and abs(y) < 3.0)
        drone = FakeDrone([0.0, 0.0, 10.0], velocity=(10.0, 0.0, 0.0))
        move_drone(drone, 0.1, map_grid=grid, min_altitude=5.0)
        self.assertEqual(_AVOID_STATS["detour"], 1)
        self.assertEqual(_AVOID_STATS["climb"], 0)
        self.assertAlmostEqual(drone.position[2], 10.0, places=6)
        self.assertGreater(abs(drone.position[1]), 0.0)

    def test_climb_when_all_blocked(self):
        """四周全挡 → 回退为爬升。"""
        _reset_stats()
        grid = FakeGrid(lambda x, y: True)
        drone = FakeDrone([0.0, 0.0, 10.0], velocity=(10.0, 0.0, 0.0))
        move_drone(drone, 0.1, map_grid=grid, min_altitude=5.0)
        self.assertEqual(_AVOID_STATS["detour"], 0)
        self.assertGreaterEqual(_AVOID_STATS["climb"], 1)
        self.assertGreater(drone.position[2], 10.0)

    def test_roof_pin_when_inside_building(self):
        """已在楼内（z < roof+5）→ 直接钉到楼顶+5。"""
        _reset_stats()
        grid = FakeGrid(lambda x, y: True, roof_fn=lambda x, y: 30.0)
        drone = FakeDrone([0.0, 0.0, 10.0], velocity=(0.0, 0.0, 0.0))
        move_drone(drone, 0.1, map_grid=grid, min_altitude=5.0)
        self.assertGreaterEqual(drone.position[2], 35.0 - 1e-6)

    def test_no_descent_above_roof(self):
        """在楼顶上方水平移动时禁止下降。"""
        _reset_stats()
        grid = FakeGrid(lambda x, y: True, roof_fn=lambda x, y: 30.0)
        drone = FakeDrone([0.0, 0.0, 60.0], velocity=(10.0, 0.0, -20.0))
        move_drone(drone, 0.1, map_grid=grid, min_altitude=5.0)
        self.assertGreaterEqual(drone.position[2], 60.0 - 1e-6)
        self.assertGreaterEqual(drone.velocity[2], 0.0)


if __name__ == "__main__":
    unittest.main()
