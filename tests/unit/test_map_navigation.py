"""Map selection must not leak scene overlays or create extra Open3D windows."""
import os
import tempfile
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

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
            with patch.dict(os.environ, {"AIRCOMBAT_SCENE": "bad"}):
                with self.assertRaisesRegex(ValueError, r"simulation\.spawn_altitude"):
                    main.load_config(base)

    def test_deep_merge_does_not_mutate_inputs(self) -> None:
        base = {"a": {"b": 1}, "c": [1, 2]}
        overlay = {"a": {"d": 2}}
        out = main._deep_merge(base, overlay)
        self.assertEqual(base, {"a": {"b": 1}, "c": [1, 2]})
        self.assertEqual(out, {"a": {"b": 1, "d": 2}, "c": [1, 2]})


class MapNavigationTest(unittest.TestCase):
    def test_replay_has_no_live_references(self):
        from Visual.flight_history import FlightHistory
        from drones.base_drone import BaseDrone
        history = FlightHistory(2, 1)
        a, b = BaseDrone("a", "ScoutDrone"), BaseDrone("b", "AttackDrone")
        a._assigned_target = b
        a._cbs_path = [a.position, b.position]
        for x in (1., 2., 3.):
            a.position[0] = x
            history.capture([a, b], 90.)
        history.seek(10., False)
        frame, _ = history.read(True)
        self.assertIs(frame[0]._assigned_target, frame[1])
        self.assertEqual(frame[0]._cbs_path[0][0], 2.)
        frame[0].position[0] = 8.
        self.assertEqual(a.position[0], 3.)
        history.live()
        self.assertIsNone(history.cursor)

    def test_replay_preserves_radar_health_effects_and_event_markers(self):
        from Visual.effects import Explosion
        from Visual.flight_history import FlightHistory
        from drones.base_drone import BaseDrone
        history = FlightHistory(10, 1)
        a = BaseDrone("a", "ScoutDrone")
        a._guard_post = [1., 2., 3.]
        radar = SimpleNamespace(name="east", position=[10., 0., 5.], is_alive=lambda: True)
        history.capture([a], 200, radars=[radar], yaw={"drone_a": 1.5})
        a.position[0] = 20.
        a._guard_post[0] = 7.
        radar.position[0] = 80.
        radar.is_alive = lambda: False
        history.capture([a], 200, radars=[radar])
        event = Explosion(.3, (12., 0., 40.))
        history.capture([], 200, radars=[radar], effects=[event])
        history.capture([], 175, radars=[radar])
        history.seek(100, False)
        self.assertEqual(history.timeline().markers, ((1, "radar"), (2, "loss"), (3, "base")))
        self.assertTrue(history.frame.radars[0].is_alive())
        self.assertEqual(history.frame.radars[0].position[0], 10.)
        fleet, hp = history.read(True)
        self.assertEqual((hp, fleet[0]._recorded_yaw, fleet[0]._guard_post[0]), (200., 1.5, 1.))
        history.step(2)
        self.assertEqual(history.frame.effects, (event,))
        self.assertFalse(history.frame.radars[0].is_alive())
        history.step(20)
        self.assertEqual(history.frame.health, 175)

    def test_replay_clock_speed_and_exact_end_frame(self):
        from Visual.flight_history import FlightHistory
        history = FlightHistory(10, 3)
        with self.assertRaises(ValueError):
            history.seek(5., False)
        for i in range(32):
            history.capture([], i)
        history.seek(2., True)
        self.assertEqual(history.frame.health, 11)
        history.capture([], 42.)
        self.assertFalse(history.tick(1.))
        self.assertFalse(history.tick(1.08))
        self.assertTrue(history.tick(1.4))
        self.assertEqual(history.frame.health, 15)
        history.change_rate()
        history.tick(2.)
        history.tick(2.2)
        self.assertEqual((history.rate, history.frame.health), (2., 19))
        history.change_rate()
        history.tick(3.)
        history.tick(3.6)
        self.assertEqual((history.rate, history.frame.health), (.5, 22))
        history.step(-1)
        self.assertFalse(history.playing)
        history.toggle()
        history.tick(4.)
        history.tick(10.)
        self.assertFalse(history.playing)
        self.assertEqual(history.frame.health, 31)
        history.toggle()
        self.assertEqual(history.frame.health, 2)
        history.live()
        self.assertIsNone(history.timeline())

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

    def test_evaluation_settings_are_local_to_one_session(self):
        config = {"simulation": {"duration": 300}, "base": {"position": [1., 2., 3.]}}
        display_type = main.Open3DDisplay
        with patch.object(main, "_run_round", return_value=({"frames": 90}, None)) as run:
            result = main.run_simulation(config, headless=True, seed=3, seconds=3)
        settings, display = run.call_args.args
        self.assertIsNone(display)
        self.assertEqual(result["frames"], 90)
        self.assertEqual(settings["simulation"], {"duration": 3, "headless": True})
        settings["base"]["position"][2] = 99.
        self.assertEqual(config["base"]["position"][2], 3.)
        self.assertEqual(config["simulation"], {"duration": 300})
        self.assertIs(main.Open3DDisplay, display_type)

    def test_cli_rejects_invalid_evaluations_before_starting(self):
        with patch.object(main, "run_simulation") as run, patch("sys.stderr"):
            for argv in (["--headless", "--seconds", "nan"], ["--seconds", "0"],
                         ["--seed", "-1"], ["--report", "round.json"]):
                with self.subTest(argv=argv), self.assertRaises(SystemExit) as exc:
                    main.cli(argv)
                self.assertEqual(exc.exception.code, 2)
            run.assert_not_called()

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
