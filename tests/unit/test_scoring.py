"""S6.10b 评分口径单测：基地优先（纯函数）。"""

from __future__ import annotations

import unittest

from tools.eval_baseline import compute_score


def _m(hp=500.0, radars=2, ak=0, dk=0, destroyed=False, hits=0):
    return {
        "base_health": float(hp),
        "base_destroyed": bool(destroyed),
        "base_hits": int(hits),
        "attackers_killed": int(ak),
        "defenders_killed": int(dk),
        "radars": [{"name": f"R{i}", "health": 0.0 if i >= radars else 200.0,
                    "destroyed": i >= radars, "hits": 0} for i in range(2)],
        "sim_seconds": 40.0,
        "frames": 1200,
    }


class ComputeScoreTest(unittest.TestCase):
    def test_base_hit_costs_25(self) -> None:
        """基地挨一发（hp-25、hits+1）→ 分数 −25。"""
        before = compute_score(_m(hp=500.0, hits=0))
        after = compute_score(_m(hp=475.0, hits=1))
        self.assertAlmostEqual(after - before, -25.0)

    def test_attacker_kill_plus_6(self) -> None:
        self.assertAlmostEqual(compute_score(_m(ak=3)) - compute_score(_m(ak=2)), 6.0)

    def test_defender_death_minus_2(self) -> None:
        self.assertAlmostEqual(compute_score(_m(dk=3)) - compute_score(_m(dk=2)), -2.0)

    def test_radar_destroyed_minus_10(self) -> None:
        two = compute_score(_m(radars=2))
        one = compute_score(_m(radars=1))
        self.assertAlmostEqual(one - two, -10.0)

    def test_base_destroyed_penalty_and_bounds(self) -> None:
        alive = compute_score(_m(hp=500.0, ak=40, dk=10))
        dead = compute_score(_m(hp=0.0, ak=40, dk=10, destroyed=True))
        # 摧毁额外 −100；同时 hp 归零（-500），且比"同样战果但未摧毁"更低
        self.assertAlmostEqual(dead - alive, -600.0)
        self.assertLess(dead, compute_score(_m(hp=0.0, ak=40, dk=10)))


if __name__ == "__main__":
    unittest.main()
