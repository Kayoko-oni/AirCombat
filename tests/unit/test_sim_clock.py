"""S4.5 时钟契约：仿真必须由帧号驱动，而不是墙钟。

锁定的不变量：
1. 循环由 `total_frames` / `frame_idx` 驱动，`sim_elapsed = frame_idx / fps`；
2. 不再出现 `time.time() - start_time` 这种墙钟推进；
3. `time.sleep` 只在有窗口（display 非 None）时执行；
4. CBS 节流/退避显式传入仿真时间 `now=current_time`。
"""

from __future__ import annotations

import re
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
MAIN = (REPO / "main.py").read_text(encoding="utf-8")


def _has(pattern: str) -> bool:
    return re.search(pattern, MAIN, re.S) is not None


class SimClockTest(unittest.TestCase):
    def test_frame_driven_loop(self) -> None:
        self.assertTrue(_has(r"total_frames = int\(round\(duration \* fps\)\)"))
        self.assertTrue(_has(r"while \(total_frames is None or frame_idx < total_frames\)"))
        self.assertTrue(_has(r"frame_idx \+= 1"))
        self.assertTrue(_has(r"sim_elapsed = frame_idx / fps"))

    def test_no_wall_clock_elapsed(self) -> None:
        self.assertFalse(_has(r"sim_elapsed = time\.time\(\) - start_time"),
                         "仿真时间不得再用墙钟推导")

    def test_sleep_only_with_display(self) -> None:
        self.assertTrue(_has(r"if display is not None and elapsed < frame_time:"),
                        "headless 时必须全速（不 sleep）")

    def test_cbs_uses_sim_time(self) -> None:
        self.assertTrue(_has(r"_cbs_plan_allowed\(now=current_time\)"))
        self.assertTrue(_has(r"_note_cbs_result\(bool\(plans\), now=current_time\)"))

    def test_assignment_throttle_uses_sim_time(self) -> None:
        self.assertTrue(_has(r"_assignment_needs_refresh\(free_defenders, visible_offensive, now=current_time\)"))
        self.assertTrue(_has(r'_assignment_cache\["time"\] = current_time'))


if __name__ == "__main__":
    unittest.main()
