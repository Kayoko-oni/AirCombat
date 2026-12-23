"""Open3D shutdown order. No native window or GPU required."""
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

try:
    from Visual import open3d_display as visual
except ModuleNotFoundError as exc:
    if exc.name != "open3d":
        raise
    visual = None


@unittest.skipIf(visual is None, "Open3D unavailable")
class DisplayShutdownTest(unittest.TestCase):
    def setUp(self):
        self.view = visual.Open3DDisplay.__new__(visual.Open3DDisplay)
        self.view.app = Mock()
        self.view.window = Mock()
        self.view.scene = object()
        self.view.scene_widget = object()
        self.view.o3d = SimpleNamespace(__version__="0.20.0", __file__=__file__)
        self.view.is_open = True

    def test_os_close_still_releases_engine_once(self):
        view = self.view
        self.assertTrue(view._on_close())
        self.assertIsNone(view.scene)
        self.assertIsNone(view.scene_widget)
        events = []
        view.app.quit.side_effect = lambda: events.append("quit")
        view.app.run_one_tick.side_effect = lambda: events.append("drain")
        destroy = Mock(side_effect=lambda: events.append("destroy"))
        with patch.object(visual, "os", SimpleNamespace(name="nt")), \
                patch.object(visual.ctypes, "CDLL") as library:
            library.return_value = Mock()
            setattr(library.return_value,
                    "?DestroyInstance@EngineInstance@rendering@visualization@open3d@@SAXXZ",
                    destroy)
            view.close_window()
            view.close_window()
        self.assertEqual(events, ["quit", "drain", "destroy"])

    def test_quit_stops_commands_before_final_cleanup(self):
        view = self.view
        window = view.window
        view._cmd_queue = ["quit", "pause"]
        view.process_commands()
        self.assertFalse(view.is_open)
        self.assertFalse(view.paused)
        window.post_redraw.assert_not_called()
        view.app.quit.assert_not_called()
        with patch.object(visual, "_release_filament") as release:
            view.close_window()
        view.app.quit.assert_called_once()
        release.assert_called_once_with(view.app, view.o3d)

    def test_other_versions_use_standard_shutdown(self):
        self.view.o3d.__version__ = "0.19.0"
        with patch.object(visual.ctypes, "CDLL") as library:
            self.view.close_window()
        library.assert_not_called()
        self.view.app.quit.assert_called_once()
        self.view.app.run_one_tick.assert_not_called()
