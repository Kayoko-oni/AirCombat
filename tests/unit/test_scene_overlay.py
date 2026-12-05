"""S8b-4c 场景覆盖自检：缺键必须报错 + 深合并不改入参。"""

from __future__ import annotations

import os
import tempfile
import unittest
from pathlib import Path

import main


class SceneOverlayTest(unittest.TestCase):
    def test_missing_key_raises_value_error(self) -> None:
        """缺 simulation.spawn_altitude 的临时场景 → ValueError 且列出缺失键。"""
        with tempfile.TemporaryDirectory() as tmp:
            base = Path(tmp) / "config.yaml"
            base.write_text("visual:\n  background_extent: 1000\n", encoding="utf-8")
            scenes = Path(tmp) / "scenes"
            scenes.mkdir()
            (scenes / "bad.yaml").write_text(
                "scene:\n  name: bad\n"
                "visual:\n  background_backend: model\n"
                "  background_asset: x.glb\n  background_extent: 80\n"
                "base:\n  position: [0, 0, 0]\n"
                "simulation:\n  spawn_band: [1, 2, 3]\n",
                encoding="utf-8")
            old = os.environ.get("AIRCOMBAT_SCENE")
            os.environ["AIRCOMBAT_SCENE"] = "bad"
            try:
                with self.assertRaises(ValueError) as ctx:
                    main.load_config(base)
                self.assertIn("simulation.spawn_altitude", str(ctx.exception))
            finally:
                if old is None:
                    os.environ.pop("AIRCOMBAT_SCENE", None)
                else:
                    os.environ["AIRCOMBAT_SCENE"] = old

    def test_deep_merge_does_not_mutate_inputs(self) -> None:
        base = {"a": {"b": 1}, "c": [1, 2]}
        overlay = {"a": {"d": 2}}
        out = main._deep_merge(base, overlay)
        self.assertEqual(base, {"a": {"b": 1}, "c": [1, 2]})
        self.assertEqual(out, {"a": {"b": 1, "d": 2}, "c": [1, 2]})


if __name__ == "__main__":
    unittest.main()
