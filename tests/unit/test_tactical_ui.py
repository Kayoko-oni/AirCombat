"""Instrument rendering and input checks, independent of a display server."""

from types import SimpleNamespace as Obj
from unittest import TestCase
from unittest.mock import Mock, patch

import numpy as np

from Visual import tactical_ui as ui
from Visual.cockpit import Cockpit
from Visual.observer import Observer
from Visual.flight_history import FlightHistory
from drones.base_drone import BaseDrone


class TacticalUITest(TestCase):
    def test_disjoint_panels_and_click_targets(self):
        toggles = dict(paths=True, trails=False, dashed=False, panel=True)
        for w, h, dpi in [
            (640, 480, 1),
            (1024, 768, 1.5),
            (1280, 720, 1.25),
            (1540, 939, 1),
            (2560, 1494, 1.5),
        ]:
            for console in (True, False):
                with self.subTest(width=w, console=console):
                    layout = ui.layout(w, h, dpi, True, console)
                    self.assertEqual(layout.side[0], layout.scene[2])
                    self.assertEqual(layout.scene[2] + layout.side[2], w)
                    self.assertEqual(layout.top[3] + layout.scene[3], layout.bottom[1])
                    self.assertEqual(layout.bottom[1] + layout.bottom[3], h)
                    self.assertEqual(ui.layout(w, h, dpi, False, console).scene[2], w)
                    top = ui.toolbar(
                        layout.top, layout.scale, None, "city", None, False, False, False, 12
                    )
                    bottom = ui.controls(layout.bottom, layout.scale, None, toggles, console, "")
                    side = ui.sidebar(layout.side, layout.scale, None, ui.Snapshot())
                    self.assertNotIn("city", top.buttons)
                    self.assertEqual("run" in bottom.buttons, console)
                    self.assertEqual(side.image.size, layout.side[2:])
                    for strip in (top, bottom):
                        for key, (x, y, r, b) in strip.buttons.items():
                            self.assertTrue(0 <= x < r <= strip.image.width)
                            self.assertTrue(0 <= y < b <= strip.image.height)
                            for u, v in ((x, y), ((x + r) // 2, (y + b) // 2), (r - 1, b - 1)):
                                self.assertEqual(strip.hit(u, v), key)

    def test_replay_timeline_is_clickable_without_overlapping_layers(self):
        from Visual.flight_history import Timeline
        toggles = dict(paths=True, trails=False, dashed=False, panel=True)
        timeline = Timeline(123, 299, 30., True, 2., ((8, "base"), (100, "radar"), (201, "loss")))
        for width, height, dpi in [(600, 440, 1), (810, 560, 1.5), (1540, 1000, 1.5), (1920, 1080, 1)]:
            layout = ui.layout(width, height, dpi, review=True)
            strip = ui.controls(layout.bottom, layout.scale, None, toggles, False, "", timeline)
            for name in ("hold", "previous", "next", "speed", "scrub", "review", "trails", "console"):
                x, y, r, b = strip.buttons[name]
                self.assertEqual(strip.hit(x, y), name)
                self.assertEqual(strip.hit(r-1, b-1), name)
                self.assertLessEqual(r, width)
                self.assertLessEqual(b, strip.image.height)
            self.assertGreater(strip.buttons["scrub"][2]-strip.buttons["scrub"][0], width*.25)

    def test_map_controls_during_loading_pause_and_round_end(self):
        rect = (0, 0, 1000, 64)

        def targets(loading=None, paused=False, finished=False):
            return ui.toolbar(rect, 1, None, "coast", loading, paused, finished, False, 0).buttons

        self.assertFalse(targets(loading="city"))
        self.assertEqual(set(targets(paused=True)), {"city", "ruined", "restart", "resume"})
        self.assertEqual(set(targets(finished=True)), {"city", "ruined", "restart"})

    def test_snapshot_excludes_destroyed_units_and_inactive_sites(self):
        drones = [
            Obj(drone_type=kind, destroyed=dead, position=(5, 10, 8), _cbs_path=[1, 2])
            for kind, dead in [("AttackDrone", False), ("InterceptorDrone", False), ("TankDrone", True)]
        ]
        sites = [Obj(is_alive=lambda: True, position=(8, 9, 10)), Obj(is_alive=lambda: False)]
        snapshot = ui.Snapshot.read(drones, 75, sites, {"base": {"health": 300}}, 29.9)
        self.assertEqual(snapshot.counts, (1, 0, 0, 0, 1))
        self.assertEqual(len(snapshot.contacts), 2)
        self.assertEqual(snapshot.plans, 1)
        self.assertEqual(snapshot.radars, ((8, 9),))
        self.assertEqual(snapshot.radar_count, 2)
        self.assertEqual(snapshot.hp, 0.25)

    def test_paint_cache_updates_only_changed_panel(self):
        view = Mock(
            is_open=True,
            current_map="city",
            requested_map=None,
            paused=False,
            _round_over=False,
            _sim_elapsed=1.1,
            show_paths=False,
            enable_trails=False,
            enable_dashed_lines=False,
        )
        view.gui.ImageWidget.side_effect = lambda: Mock()
        deck = Cockpit(view)
        deck.layout = ui.layout(1024, 768, 1.0)
        deck.render()
        deck.render()
        view._sim_elapsed += 1
        deck.render()
        self.assertEqual(deck.widgets["top"].update_image.call_count, 2)
        deck.widgets["side"].update_image.assert_called_once()
        deck.widgets["bottom"].update_image.assert_called_once()

    def test_radar_squad_pick_and_replay_profile_end_on_the_selected_frame(self):
        wing = BaseDrone("wing", "AttackDrone", [120., 100., 40.])
        tip = BaseDrone("lead", "TankDrone", [135., 100., 50.])
        wing._squad_id = tip._squad_id = 5
        wing._wing, tip._wing = -1, 0
        history = FlightHistory(10, 5)
        for tick in range(25):
            tip.position[2] = 50.+tick
            history.capture([wing, tip], 250.)
        history.seek(1., False)
        fleet, hp = history.read(True)
        trace = history.trace("lead")
        self.assertEqual(trace[-1], (0., 64., 0.))
        self.assertLessEqual(max(p[1] for p in trace), 64.)
        snap = ui.Snapshot.read(fleet, hp, [], {}, 30)
        panel = ui.sidebar((0, 0, 268, 620), 1., None, snap)
        self.assertEqual(len(panel.picks), 1)
        x, y, _ = panel.picks[0]
        self.assertEqual(panel.hit(x, y), "watch/lead")
        snap = ui.Snapshot.read(fleet, hp, [], {}, 30, "lead", trace, True)
        self.assertEqual(snap.watch.position[2], 64.)
        for h in (225, 478, 820):
            panel = ui.sidebar((0, 0, 268, h), 1., None, snap)
            self.assertTrue({"watch_prev", "watch_next", "overview"} <= panel.buttons.keys())
            if h == 478:
                self.assertIn("chart", panel.buttons)
                self.assertFalse(panel.picks)

    def test_observer_zoom_selection_and_roof_clearance(self):
        from utils.map_grid import MapGrid
        grid = MapGrid([], bounds=(-200, -200, 200, 200))
        unit = BaseDrone("A", "AttackDrone", [0., 0., 60.])
        view = Observer(azimuth=0.)
        view.cycle([unit])
        orig = tuple(unit.position)
        _, eye, _ = view.pose([unit], grid)
        grid.obstacle_height[grid.world_to_grid(30, 0)] = 110.
        center, lifted, _ = view.pose([unit], grid)
        self.assertGreater(lifted[2], eye[2])
        self.assertEqual(tuple(unit.position), orig)
        view.zoom(1.)
        self.assertLess(view.distance, 150.)
        view.orbit(0, 1e5)
        self.assertLess(view.pitch, np.pi/2)
        self.assertIsNone(view.pose([], grid))
        self.assertEqual(view.name, unit.name)
        model = np.eye(4)
        model[:3, 3] = -center
        camera = Obj(get_projection_matrix=lambda: np.eye(4), get_view_matrix=lambda: model)
        self.assertEqual(view.pick([unit], camera, 640, 400, 320, 200, 9), "A")
        self.assertIsNone(view.pick([unit], camera, 640, 400, 101, 225, 9))
        unit.destroyed = True
        self.assertIsNone(view.pick([unit], camera, 640, 400, 320, 200, 9))

    def test_english_fallback(self):
        with patch.object(ui, "CHINESE", False):
            self.assertEqual(ui.tr(*ui.MAPS["city"]), "City")
            self.assertIn(
                "restart",
                ui.toolbar((0, 0, 720, 64), 1, None, "city", None, False, False, False, 0).buttons,
            )
