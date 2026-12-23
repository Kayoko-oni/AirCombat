"""Map selection must not leak scene overlays or create extra Open3D windows."""
import os
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import main


class MapNavigationTest(unittest.TestCase):
    @patch.dict(os.environ, {"AIRCOMBAT_SCENE": "coast"})
    def test_map_selection_ignores_startup_overlay(self):
        path = Path(main.__file__).with_name("config.yaml")
        self.assertTrue(main.load_config(path)["visual"]["water"])
        for name, asset in (("ruined", "city_ruined.glb"), ("coast", "coast.glb"),
                            ("city", "city.glb")):
            cfg = main.load_config(path, scene=name)
            self.assertEqual(Path(cfg["visual"]["background_asset"]).name, asset)
            self.assertEqual(bool(cfg["visual"].get("water")), name == "coast")
        self.assertEqual(os.environ["AIRCOMBAT_SCENE"], "coast")

    def test_switch_keeps_window_and_returns_last_result(self):
        display = Mock()
        background = object()
        first = {"scene": {"name": "city"}}
        second = {"scene": {"name": "coast"}}
        with patch.object(main, "_run_round", side_effect=[
            ({}, (display, second, background)), ({"frames": 1}, None),
        ]) as run:
            self.assertEqual(main.run_simulation(first), {"frames": 1})
        display.replace_map.assert_called_once_with(second, background)
        run.assert_called_with(second, display)

    def test_failure_preserves_old_round(self):
        display = SimpleNamespace(is_open=True, requested_map="missing", map_failed=Mock(),
                                  app=Mock(), process_commands=Mock())
        with patch.object(main, "_prepare_map", side_effect=FileNotFoundError), \
                self.assertLogs(main.LOGGER, level="ERROR"):
            self.assertIsNone(main._poll_map_change(display))
        self.assertTrue(display.is_open)
        display.map_failed.assert_called_once()

    def test_pause_and_display_preferences_survive(self):
        try:
            from Visual.open3d_display import Open3DDisplay
        except ModuleNotFoundError as exc:
            if exc.name == "open3d":
                self.skipTest("Open3D not installed")
            raise
        view = Open3DDisplay.__new__(Open3DDisplay)
        view.paused = view.show_paths = view.enable_trails = True
        view._round_over = False
        view.requested_map = None
        view.current_map = "city"
        view._cmd_feedback = None
        view.scene, view.window = Mock(), Mock()
        view._refresh_map_controls, view._reset_camera = Mock(), Mock()
        view.drone_geoms, view._drone_yaw, view._radar_indicator_info = {"old": 1}, {}, {}
        view.active_effects, view._effect_handled, view.dynamic_geometries = {}, set(), {"old"}
        bg = SimpleNamespace(grid=object(), mesh=object())
        view._request_map("coast")
        view._request_map("ruined")
        self.assertEqual(view.requested_map, "coast")
        cfg = main.load_config(Path(main.__file__).with_name("config.yaml"), scene="coast")
        view.replace_map(cfg, bg)
        self.assertIs(view.map_grid, bg.grid)
        self.assertTrue(view.paused and view.show_paths and view.enable_trails)
        self.assertFalse(view.drone_geoms or view.dynamic_geometries)
        self.assertIsNone(view.requested_map)
        self.assertEqual(view.current_map, "coast")
        view._request_map("coast")
        self.assertIsNone(view.requested_map)
        view._request_map("coast", restart=True)
        self.assertEqual(view.requested_map, "coast")
