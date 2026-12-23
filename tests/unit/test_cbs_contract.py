"""主循环与 CBS 的批量上限、调度调用和路径跟踪契约。"""
import inspect
import re
import unittest
from pathlib import Path

import main
from algorithms.cbs_pathplan import cbs_plan_paths

REPO = Path(__file__).resolve().parents[2]
MAIN = (REPO / "main.py").read_text(encoding="utf-8")


def _has(pattern: str) -> bool:
    return re.search(pattern, MAIN, re.S) is not None


class CbsAgentCapContractTest(unittest.TestCase):
    """截断上限必须与规划器的 max_agents 语义保持一致。"""

    def test_cap_does_not_exceed_planner_default(self) -> None:
        """主循环的批量上限应与规划器的默认容量兼容。"""
        planner_default = inspect.signature(cbs_plan_paths).parameters["max_agents"].default

        self.assertLessEqual(main._CBS_MAX_AGENTS, planner_default)

    def test_cap_is_positive(self) -> None:
        """截断值必须为正，否则不会规划任何 agent。"""
        self.assertGreater(main._CBS_MAX_AGENTS, 0)

    def test_planner_returns_padded_partial_for_oversized_batch(self) -> None:
        """新 CBS 对超限 batch 返回对齐的部分解，尾部为空路径。"""
        class _FakeMapGrid:
            width = 10
            height = 10
            cell_size = 1.0

            @staticmethod
            def is_grid_occupied(x: int, y: int) -> bool:
                return False

            @staticmethod
            def world_to_grid(x: float, y: float):
                return int(x), int(y)

            @staticmethod
            def grid_to_world(gx: int, gy: int):
                return float(gx), float(gy)

        agents = [([0, 0], [5, 5]) for _ in range(main._CBS_MAX_AGENTS + 1)]

        result = cbs_plan_paths(agents, map_grid=_FakeMapGrid(), max_agents=main._CBS_MAX_AGENTS)

        self.assertEqual(len(result), len(agents))
        self.assertEqual(result[-1], [])


class CbsGlueContractTest(unittest.TestCase):
    def test_1_cbs_import_inside_update_chase_strategy(self) -> None:
        """① 规划入口必须在 update_chase_strategy 内部 import。"""
        self.assertTrue(_has(r"from algorithms\.cbs_pathplan import cbs_plan_schedules"))

    def test_2_cbs_call_signature(self) -> None:
        """② 调用点必须传 map_grid / max_agents / time_limit_ms / tick_seconds。"""
        self.assertTrue(_has(
            r"cbs_plan_schedules\(\s*plan_inputs,\s*map_grid=map_grid,\s*"
            r"max_agents=_CBS_MAX_AGENTS,\s*time_limit_ms=_CBS_TIME_LIMIT_MS,\s*"
            r"tick_seconds=tick_seconds"))

    def test_3_cbs_result_cache_roundtrip(self) -> None:
        """③ 规划结果必须写入并读取 `_last_cbs_paths` 缓存。"""
        self.assertTrue(_has(r"getattr\(update_chase_strategy, \"_last_cbs_paths\", None\)"))
        self.assertTrue(_has(r"update_chase_strategy\._last_cbs_paths = plans"))

    def test_4_follower_attach_point(self) -> None:
        """④ 路径更新时必须挂上 PathFollower。"""
        self.assertTrue(_has(r"defender\._path_follower = follower"))

    def test_5_path_echo_for_visualization(self) -> None:
        """⑤ 必须把路径回写 `_cbs_path` / `_cbs_goal`（渲染层唯一数据源）。"""
        self.assertTrue(_has(r"defender\._cbs_path = points"))
        self.assertTrue(_has(r"defender\._cbs_goal = points\[-1\]"))

    def test_6_follower_tick_and_clear_point(self) -> None:
        """⑥ 每帧必须推进 follower，且路径失效时清空（否则沿旧路径飞）。"""
        self.assertTrue(_has(r"def update_path_followers\(drones, sim_time\)"))
        self.assertTrue(_has(r"drone\._path_follower = None"))

    def test_8_sim_time_and_plan_speed_passed(self) -> None:
        """S2 补充①：run_simulation 调用 update_chase_strategy 必须带 sim_time/plan_speed。"""
        self.assertTrue(_has(r"sim_time=sim_elapsed,\s*plan_speed=plan_speed"))

    def test_9_update_path_followers_call(self) -> None:
        """S2 补充②：紧跟其后必须调用 update_path_followers(alive_drones, sim_elapsed)。"""
        self.assertTrue(_has(r"update_path_followers\(alive_drones,\s*sim_elapsed\)"))

    def test_10_move_drone_passes_map_grid(self) -> None:
        """S2 补充③：move_drone 必须把 map_grid 传下去（否则避障失效）。"""
        self.assertTrue(_has(r"move_drone\(\s*drone,\s*frame_time,\s*map_grid="))

    def test_7_cbs_signature_is_callable(self) -> None:
        """函数签名可用：空输入返回空列表（不抛异常）。"""
        from algorithms.cbs_pathplan import cbs_plan_schedules

        self.assertEqual(cbs_plan_schedules([], map_grid=None), [])


if __name__ == "__main__":
    unittest.main()
