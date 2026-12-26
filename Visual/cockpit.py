"""Native Open3D event bridge for the three instrument panels."""

import time
import numpy as np
from Visual import tactical_ui as ui


class Cockpit:
    def __init__(self, view):
        self.view = view
        self.show_panel = True
        self.chart = True
        self.console = False
        self.feedback = ""
        self.hover = self.pressed = None
        self.failed = False
        self.layout = None
        self.snapshot = ui.Snapshot()
        self.next_update = 0.0
        self.widgets, self.strips, self.cache = {}, {}, {}
        for name in ("top", "side", "bottom"):
            widget = view.gui.ImageWidget()
            widget.set_on_mouse(lambda e, name=name: self.mouse(name, e))
            view.window.add_child(widget)
            self.widgets[name] = widget
        self.editor = view.gui.TextEdit()
        self.editor.placeholder_text = "help"
        self.editor.visible = False
        self.editor.set_on_value_changed(view._on_cmd_value_changed)
        view.window.add_child(self.editor)

    def resize(self):
        v = self.view
        r = v.window.content_rect
        if r.width < 32 or r.height < 32:
            return
        dpi = v.window.theme.font_size / 16
        review = isinstance(getattr(getattr(v, "_history", None), "cursor", None), int)
        layout = ui.layout(r.width, r.height, dpi, self.show_panel, self.console, review)
        if self.layout == layout:
            return False
        self.layout = layout

        def frame(x, y, w, h):
            return v.gui.Rect(r.x + x, r.y + y, w, h)

        v.scene_widget.frame = frame(*layout.scene)
        for key, widget in self.widgets.items():
            rect = getattr(layout, key)
            widget.visible = rect[2] > 0
            if widget.visible:
                widget.frame = frame(*rect)
        self.editor.visible = self.console
        if self.console:
            k = layout.scale
            self.editor.frame = frame(
                round(47 * k), layout.bottom[1] + round(47 * k), r.width - round(382 * k), round(23 * k)
            )
        self.render()
        return True

    def paint(self, name, painter, *values):
        rect = getattr(self.layout, name)
        if not rect[2]:
            return
        hover = self.hover if name in self.strips and self.hover in self.strips[name].buttons else None
        args = (rect, self.layout.scale, hover, *values)
        if self.cache.get(name) == args:
            return
        strip = painter(*args)
        self.widgets[name].update_image(self.view.o3d.geometry.Image(np.array(strip.image)))
        self.strips[name] = strip
        self.cache[name] = args

    def render(self):
        v = self.view
        if self.layout is None or not v.is_open:
            return
        history = getattr(v, "_history", None)
        replay = isinstance(getattr(history, "cursor", None), int)
        elapsed = history.frame.elapsed if replay else v._sim_elapsed
        self.paint(
            "top",
            ui.toolbar,
            v.current_map,
            v.requested_map,
            v.paused,
            v._round_over,
            self.failed,
            max(0, int(elapsed+1e-6)),
            replay,
        )
        self.paint("side", ui.sidebar, self.snapshot)
        toggles = dict(
            paths=v.show_paths,
            trails=v.enable_trails,
            dashed=v.enable_dashed_lines,
            panel=self.show_panel,
            follow=isinstance(getattr(getattr(v, "_observer", None), "name", None), str),
        )
        timeline = history.timeline() if replay else None
        self.paint("bottom", ui.controls, toggles, self.console, self.feedback if self.console else "",
                   timeline, bool(history and history.frames) and not v.requested_map)

    def sample(self, drones, hp, force=False):
        now = time.monotonic()
        if not force and now < self.next_update:
            return
        v = self.view
        self.next_update = now + 0.2
        if self.show_panel:
            frame = v._history.frame
            radars = frame.radars if frame is not None else v._pending_radars
            name = v._observer.name
            trace = v._history.trace(name) if name else ()
            self.snapshot = ui.Snapshot.read(drones, hp, radars, v._config or {}, v._fps_current,
                                             name, trace, self.chart)
        self.render()

    def mouse(self, name, event):
        v = self.view
        g = v.gui
        if not v.is_open or name not in self.strips:
            return g.Widget.EventCallbackResult.IGNORED
        f = self.widgets[name].frame
        key = self.strips[name].hit(event.x - f.x, event.y - f.y)
        if event.type == g.MouseEvent.Type.BUTTON_DOWN and event.is_button_down(g.MouseButton.LEFT):
            self.pressed = key
        if self.pressed == "scrub" and "scrub" in self.strips[name].buttons:
            left, _, right, _ = self.strips[name].buttons["scrub"]
            fraction = min(1., max(0., (event.x-f.x-left)/max(1, right-left)))
            # Coalesce drag messages until the next GUI tick.
            if v._cmd_queue and v._cmd_queue[-1].startswith("scrub "):
                v._cmd_queue.pop()
            v._cmd_queue.append(f"scrub {fraction}")
        if event.type == g.MouseEvent.Type.BUTTON_UP:
            pressed, self.pressed = self.pressed, None
            if key and pressed == key and key != "scrub":
                self.activate(key)
        if self.hover != key:
            self.hover = key
            self.render()
            v.window.post_redraw()
        return g.Widget.EventCallbackResult.CONSUMED

    def activate(self, key):
        v = self.view
        if key in ui.MAPS:
            v._request_map(key)
        elif key == "restart":
            v._request_map(v.current_map, restart=True)
        elif key == "chart":
            self.chart = not self.chart
            v._sample_displayed()
        elif key.startswith("watch/") or key in ("follow", "watch_prev", "watch_next", "overview"):
            v._observe(key)
        elif key == "top":
            v._reset_camera(overhead=True)
        elif key in ("panel", "console"):
            if key == "panel":
                self.show_panel = not self.show_panel
                if self.show_panel:
                    v._sample_displayed()
            else:
                self.console = not self.console
            v.window.set_needs_layout()
            if not self.console:
                v.window.set_focus_widget(v.scene_widget)
        elif key == "review":
            if self.console:
                self.activate("console")
            v._cmd_queue.append("live" if v._history.cursor is not None else "seek 5")
        elif key == "run":
            v._submit_cmd()
        elif key == "paste":
            v._paste_into_edit()
        else:
            v._cmd_queue.append(key)
        v.window.post_redraw()
