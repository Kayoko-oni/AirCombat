"""S5b 雷达/ARD 契约：D-009 随机流解耦 + 雷达攻击机行为。"""

from __future__ import annotations

import random
import unittest

from base.radar_facility import build_radars, pick_radar_target, RadarFacility
from drones.offensive.anti_radiation_drone import AntiRadiationDrone


BASE = [-10.0, -25.0, 0.0]
CFG = {"radar": {"count": 2, "health": 200.0, "detect_radius": 700.0,
                 "base_distance_min": 150.0, "base_distance_max": 450.0,
                 "min_separation": 400.0, "candidate_samples": 600,
                 "placement_seed": 20261203}}


class RadarRngTest(unittest.TestCase):
    """D-009：雷达布局不得扰动全局随机流。"""

    def test_global_random_state_untouched(self) -> None:
        random.seed(12345)
        before = random.getstate()
        build_radars(CFG, BASE, map_grid=None)
        self.assertEqual(before, random.getstate())

    def test_build_is_reproducible(self) -> None:
        a = [tuple(r.position[:2]) for r in build_radars(CFG, BASE, map_grid=None)]
        b = [tuple(r.position[:2]) for r in build_radars(CFG, BASE, map_grid=None)]
        self.assertEqual(a, b)

    def test_placement_seed_changes_layout(self) -> None:
        other = {"radar": dict(CFG["radar"], placement_seed=999)}
        a = [tuple(r.position[:2]) for r in build_radars(CFG, BASE, map_grid=None)]
        b = [tuple(r.position[:2]) for r in build_radars(other, BASE, map_grid=None)]
        self.assertNotEqual(a, b)


class RadarTargetingTest(unittest.TestCase):
    def test_pick_nearest(self) -> None:
        rs = [RadarFacility("R1", [100, 0]), RadarFacility("R2", [-100, 0])]
        self.assertEqual(pick_radar_target(rs, [90, 0]).name, "R1")
        self.assertEqual(pick_radar_target(rs, [-90, 0]).name, "R2")

    def test_pick_none_when_all_dead(self) -> None:
        rs = [RadarFacility("R1", [100, 0]), RadarFacility("R2", [-100, 0])]
        for r in rs:
            r.take_damage(999)
        self.assertIsNone(pick_radar_target(rs, [0, 0]))
        self.assertIsNone(pick_radar_target([]))

    def test_pick_without_reference_returns_first(self) -> None:
        rs = [RadarFacility("R1", [100, 0]), RadarFacility("R2", [-100, 0])]
        self.assertEqual(pick_radar_target(rs).name, "R1")


class ArdAttackTest(unittest.TestCase):
    def test_assign_and_target_position(self) -> None:
        ard = AntiRadiationDrone("ARD-1", [0, 0, 100], {"attack_power": 25.0})
        self.assertIsNone(ard.target_position)
        radar = RadarFacility("R1", [200, 0])
        ard.assign_radar(radar)
        self.assertEqual(ard.target_position, [200.0, 0.0, 0.0])

    def test_hit_out_of_range_does_nothing(self) -> None:
        ard = AntiRadiationDrone("ARD-1", [0, 0, 100], {"attack_power": 25.0, "attack_radius": 15.0})
        radar = RadarFacility("R1", [200, 0])
        ard.assign_radar(radar)
        self.assertFalse(ard.try_hit_radar())
        self.assertTrue(ard.is_alive())
        self.assertEqual(radar.health, radar.max_health)

    def test_hit_in_range_damages_and_kills(self) -> None:
        ard = AntiRadiationDrone("ARD-1", [0, 0, 100], {"attack_power": 25.0, "attack_radius": 15.0})
        radar = RadarFacility("R1", [10, 0])
        ard.assign_radar(radar)
        self.assertTrue(ard.try_hit_radar())
        self.assertEqual(radar.health, radar.max_health - 25.0)
        self.assertFalse(ard.is_alive())

    def test_refresh_clears_target_when_all_radars_dead(self) -> None:
        """雷达全毁后，_refresh_radar_targets 必须把 ARD 目标清空（转打基地）。"""
        import main

        ard = AntiRadiationDrone("ARD-1", [0, 0, 100], {"attack_power": 25.0})
        radar = RadarFacility("R1", [100, 0])
        ard.assign_radar(radar)
        main._RADARS = [radar]
        radar.take_damage(999)
        main._refresh_radar_targets([ard])
        self.assertIsNone(ard.radar_target)
        self.assertIsNone(ard.target_position)

    def test_no_radar_means_base_target(self) -> None:
        ard = AntiRadiationDrone("ARD-1", [0, 0, 100], {"attack_power": 25.0})
        ard.assign_radar(None)
        self.assertIsNone(ard.target_position)
        self.assertFalse(ard.try_hit_radar())


if __name__ == "__main__":
    unittest.main()
