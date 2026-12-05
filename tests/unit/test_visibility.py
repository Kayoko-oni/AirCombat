"""S6a 可见性契约：雷达覆盖 ∪ 侦察机探测，不再有"全可见"兜底。"""

from __future__ import annotations

import unittest
from types import SimpleNamespace

import main
from base.base_manager import BaseManager
from base.radar_facility import RadarFacility
from drones.offensive.anti_radiation_drone import AntiRadiationDrone


def _attacker(x, y, name="A"):
    return SimpleNamespace(name=name, position=[float(x), float(y), 100.0],
                           drone_type="AttackDrone", is_alive=lambda: True)


def _scout(x, y, name="S"):
    return SimpleNamespace(name=name, position=[float(x), float(y), 50.0],
                           drone_type="ScoutDrone", is_alive=lambda: True)


class RadarVisibilityTest(unittest.TestCase):
    def setUp(self) -> None:
        main._RADARS = [RadarFacility("R1", [0, 0], detect_radius=100.0)]

    def tearDown(self) -> None:
        main._RADARS = []

    def test_inside_radius(self) -> None:
        a = _attacker(50, 0)
        self.assertEqual(main._radar_visible([a]), [a])

    def test_outside_radius(self) -> None:
        a = _attacker(150, 0)
        self.assertEqual(main._radar_visible([a]), [])

    def test_no_radars_returns_empty(self) -> None:
        main._RADARS = []
        self.assertEqual(main._radar_visible([_attacker(0, 0)]), [])


class ScoutVisibilityTest(unittest.TestCase):
    def setUp(self) -> None:
        main._SCOUT_DETECT_RADIUS = 500.0

    def test_inside_radius(self) -> None:
        a, s = _attacker(400, 0), _scout(0, 0)
        self.assertEqual(main._scout_visible([a], [s]), [a])

    def test_outside_radius(self) -> None:
        a, s = _attacker(600, 0), _scout(0, 0)
        self.assertEqual(main._scout_visible([a], [s]), [])

    def test_no_scouts_returns_empty(self) -> None:
        self.assertEqual(main._scout_visible([_attacker(0, 0)], []), [])


class ScoutProbabilityTest(unittest.TestCase):
    def setUp(self) -> None:
        main._SCOUT_RATIO_WHEN_ALL_DOWN = 0.20

    def tearDown(self) -> None:
        main._RADARS = []

    def test_all_alive(self) -> None:
        main._RADARS = [RadarFacility("R1", [0, 0]), RadarFacility("R2", [100, 0])]
        self.assertAlmostEqual(main._scout_probability(), 0.0)

    def test_half_destroyed(self) -> None:
        r1, r2 = RadarFacility("R1", [0, 0]), RadarFacility("R2", [100, 0])
        r2.take_damage(999)
        main._RADARS = [r1, r2]
        self.assertAlmostEqual(main._scout_probability(), 0.10)

    def test_all_destroyed(self) -> None:
        r1, r2 = RadarFacility("R1", [0, 0]), RadarFacility("R2", [100, 0])
        r1.take_damage(999); r2.take_damage(999)
        main._RADARS = [r1, r2]
        self.assertAlmostEqual(main._scout_probability(), 0.20)

    def test_no_radars(self) -> None:
        main._RADARS = []
        self.assertAlmostEqual(main._scout_probability(), 1.0)


class VisibilityUnionTest(unittest.TestCase):
    def setUp(self) -> None:
        main._SCOUT_DETECT_RADIUS = 500.0
        main._RADARS = [RadarFacility("R1", [0, 0], detect_radius=100.0)]

    def tearDown(self) -> None:
        main._RADARS = []

    def test_union_dedup(self) -> None:
        a = _attacker(50, 0)          # 雷达与侦察机都能看到
        s = _scout(0, 0)
        visible = {id(d) for d in main._radar_visible([a])} | \
                  {id(d) for d in main._scout_visible([a], [s])}
        self.assertEqual(len([d for d in [a] if id(d) in visible]), 1)


class ArdBaseFallbackTest(unittest.TestCase):
    def setUp(self) -> None:
        main._RADARS = [RadarFacility("R1", [0, 0], detect_radius=100.0)]

    def tearDown(self) -> None:
        main._RADARS = []

    def test_ard_target_cleared_and_base_crash_counts(self) -> None:
        ard = AntiRadiationDrone("ARD-1", [0, 0, 100], {"attack_power": 25.0})
        radar = main._RADARS[0]
        ard.assign_radar(radar)
        radar.take_damage(999)
        main._refresh_radar_targets([ard])
        self.assertIsNone(ard.target_position)

        cfg = {"base": {"health": 400.0, "position": [0.0, 0.0, 0.0],
                        "collision_radius": 12.5}}
        bm = BaseManager(cfg)
        ard.position = [0.0, 0.0, 0.0]
        destroyed = bm.check_collisions([ard])   # 返回的是"基地是否被摧毁"，不是"是否命中"
        self.assertFalse(destroyed)
        self.assertEqual(bm.hit_count, 1)
        self.assertEqual(bm.health, 375.0)


if __name__ == "__main__":
    unittest.main()
