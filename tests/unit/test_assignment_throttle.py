"""main.py 中任务分配节流逻辑的单元测试。

覆盖点：
- 首次调用（无缓存）必须重算
- 间隔内且集合/存活状态不变时复用缓存
- 间隔到期强制重算
- 目标被摧毁立即重算
- 防守方集合变化立即重算
- 进攻方集合变化立即重算
- 重置接口清空缓存
"""

from itertools import permutations
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

import main
from algorithms import auction_assign as matching


class FakeDrone:
    """最小化无人机替身：只提供节流判定用到的 ``name`` 与 ``is_alive``。"""

    def __init__(self, name: str, alive: bool = True) -> None:
        self.name = name
        self._alive = alive

    def is_alive(self) -> bool:
        """返回存活状态。"""
        return self._alive

    def kill(self) -> None:
        """模拟被摧毁。"""
        self._alive = False


class MatchingTest(unittest.TestCase):
    def tearDown(self):
        main._reset_assignment_throttle()

    def test_rectangular_optimum_including_negative_scores(self):
        cfg = matching.ImprovedAuctionConfig(solver="exact")
        rng = np.random.default_rng(2026)
        for rows in range(1, 6):
            for cols in range(1, 6):
                value = rng.normal(-2., 1., (rows, cols))
                i, j = matching._match_indices(value, cfg)
                self.assertEqual(len(i), min(rows, cols))
                self.assertEqual(len(set(i)), len(i))
                self.assertEqual(len(set(j)), len(j))
                short = value if rows <= cols else value.T
                best = max(sum(short[r, c] for r, c in enumerate(order))
                           for order in permutations(range(max(rows, cols)), len(i)))
                self.assertAlmostEqual(value[i, j].sum(), best)

    def test_both_solvers_keep_objects_and_reset_per_round(self):
        drones = [FakeDrone(str(i)) for i in range(5)]
        score = np.array([[0., 0., 9.], [9., 0., 0.]])
        for solver in ("auction", "exact"):
            cfg = matching.ImprovedAuctionConfig(solver=solver)
            for matrix in (score, score.T):
                defenders, tasks = drones[:len(matrix)], drones[len(matrix):]
                with patch.object(matching, "_build_cma_enhanced_utility", return_value=matrix):
                    result = matching.greedy_assignment(defenders, tasks, cfg)
                for d, row in zip(defenders, matrix):
                    self.assertIs(result[d.name], tasks[row.argmax()] if row.any() else None)
                self.assertEqual(len(matching._LAST_TARGET_BY_DEFENDER), 2)
                main._reset_assignment_throttle()
                self.assertFalse(matching._LAST_TARGET_BY_DEFENDER)

    def test_fallback_when_no_responders_uses_nearest_valid_drone(self):
        def unit(x):
            return SimpleNamespace(name=str(x), position=[x, 0., 50.], velocity=[0., 0., 0.])
        group = [unit(x) for x in (40, 3, 100, 11, 8)]
        tasks = [unit(0), unit(101), unit(1200)]
        for k in (1, 4, 5):
            cfg = matching.ImprovedAuctionConfig(top_k_proposers=k, spatial_cell_size=10.,
                                                  spatial_query_radius=15., response_threshold=2.)
            value = matching._build_cma_enhanced_utility(group, tasks, cfg)
            np.testing.assert_array_equal(value.argmax(axis=0), [1, 2, 2])
            self.assertEqual(value[0, 0], -cfg.out_of_range_penalty)

    def test_scipy_unavailable_preserves_legacy_mode(self):
        with patch.object(matching, "linear_sum_assignment", None), self.assertWarns(RuntimeWarning):
            cfg = matching.ImprovedAuctionConfig(solver="exact")
        self.assertEqual(cfg.solver, "auction")


class AssignmentThrottleTest(unittest.TestCase):
    """``_assignment_needs_refresh`` 的行为契约测试。"""

    def setUp(self) -> None:
        main._reset_assignment_throttle()
        self.defenders = [FakeDrone("D-1"), FakeDrone("D-2")]
        self.attackers = [FakeDrone("A-1"), FakeDrone("A-2")]

    def _prime(self, now: float) -> None:
        """写入一份有效缓存，模拟刚完成一次重算。

        Args:
            now: 伪造的重算完成时刻。
        """
        main._assignment_cache["assignment"] = {
            "D-1": self.attackers[0],
            "D-2": self.attackers[1],
        }
        main._assignment_cache["time"] = now
        main._assignment_cache["defender_names"] = frozenset(d.name for d in self.defenders)
        main._assignment_cache["attacker_names"] = frozenset(a.name for a in self.attackers)

    def test_first_call_requires_refresh(self) -> None:
        """无缓存时应重算。"""
        needed = main._assignment_needs_refresh(self.defenders, self.attackers, now=100.0)

        self.assertTrue(needed)

    def test_reuses_cache_within_interval(self) -> None:
        """间隔内且无事件时复用缓存。"""
        self._prime(now=100.0)

        needed = main._assignment_needs_refresh(
            self.defenders, self.attackers, now=100.1, min_interval=0.25
        )

        self.assertFalse(needed)

    def test_refresh_after_interval_elapsed(self) -> None:
        """超过最小间隔后强制重算（时间兜底）。"""
        self._prime(now=100.0)

        needed = main._assignment_needs_refresh(
            self.defenders, self.attackers, now=100.26, min_interval=0.25
        )

        self.assertTrue(needed)

    def test_refresh_when_cached_target_dies(self) -> None:
        """缓存中的目标被摧毁时立即重算。"""
        self._prime(now=100.0)
        self.attackers[0].kill()

        needed = main._assignment_needs_refresh(
            self.defenders, self.attackers, now=100.05, min_interval=0.25
        )

        self.assertTrue(needed)

    def test_refresh_when_defender_set_changes(self) -> None:
        """防守方集合变化（新补充）时立即重算。"""
        self._prime(now=100.0)
        defenders = self.defenders + [FakeDrone("D-3")]

        needed = main._assignment_needs_refresh(
            defenders, self.attackers, now=100.05, min_interval=0.25
        )

        self.assertTrue(needed)

    def test_refresh_when_attacker_set_changes(self) -> None:
        """进攻方集合变化（新增目标）时立即重算。"""
        self._prime(now=100.0)
        attackers = self.attackers + [FakeDrone("A-3")]

        needed = main._assignment_needs_refresh(
            self.defenders, attackers, now=100.05, min_interval=0.25
        )

        self.assertTrue(needed)

    def test_reset_clears_cache(self) -> None:
        """重置后应回到「无缓存」状态。"""
        self._prime(now=100.0)

        main._reset_assignment_throttle()
        needed = main._assignment_needs_refresh(
            self.defenders, self.attackers, now=100.05, min_interval=0.25
        )

        self.assertTrue(needed)


if __name__ == "__main__":
    unittest.main()
