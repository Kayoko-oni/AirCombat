from typing import List
import math
import ctypes
import logging
import numpy as np

import yaml
import os
import subprocess
from pathlib import Path
from utils.map_grid import MapGrid

from drones.base_drone import BaseDrone
from Visual.cockpit import Cockpit
from Visual.observer import Observer
from Visual.flight_history import FlightHistory
from Visual.effects import Explosion, ExplosionPool
from Visual.render_utils import (
    batch_paths,
    create_drone_model_mesh,
    create_guts_base_mesh,
    batch_dashes,
    load_explosion_frames,
)


LOGGER = logging.getLogger(__name__)


def _release_filament(app, o3d):
    """Release the Windows 0.20.0 wheel's engine before DLL teardown."""
    if os.name != "nt" or o3d.__version__ != "0.20.0":
        return
    # quit() queues native windows for destruction. Drain them on the GUI
    # thread before releasing the engine, while the Vulkan device is alive.
    app.run_one_tick()
    # The Python GUI binding doesn't expose EngineInstance::DestroyInstance().
    # Use only the known static void(void) export from this Open3D installation.
    try:
        dll = ctypes.CDLL(str(Path(o3d.__file__).resolve().with_name("Open3D.dll")))
        destroy = getattr(dll, "?DestroyInstance@EngineInstance@rendering@visualization@open3d@@SAXXZ")
    except (OSError, AttributeError) as exc:
        LOGGER.warning("Open3D native shutdown unavailable: %s", exc)
        return
    destroy.argtypes = []
    destroy.restype = None
    destroy()


def _load_visual_config() -> dict:
    """读取 config.yaml 的 visual 段（S1：D1/D2 参数不走 main.py 传参）。"""
    try:
        import yaml
        cfg_path = Path(__file__).resolve().parents[1] / "config.yaml"
        return (yaml.safe_load(cfg_path.read_text(encoding="utf-8")) or {}).get("visual", {}) or {}
    except Exception:
        return {}


class Open3DDisplay:
    def __init__(self, map_size=(1000, 1000), obj_model_path=None, enable_trails=True,
                 enable_dashed_lines=True, geometry_update_every=None, minimal_mode=None):
        try:
            import open3d as o3d
            from open3d.visualization import gui, rendering
        except ImportError as exc:
            raise ImportError(
                "Open3D is required for visualization. Install it with `pip install open3d`."
            ) from exc

        self.enable_trails = enable_trails          # 是否生成轨迹线
        self.enable_dashed_lines = enable_dashed_lines  # 是否生成虚线连线
        _vis = _load_visual_config()
        self.geometry_update_every = max(1, int(
            geometry_update_every if geometry_update_every is not None
            else _vis.get("geometry_update_every", 4)))     # D1：每 N 帧重建轨迹/虚线
        self.minimal_mode = bool(
            minimal_mode if minimal_mode is not None else _vis.get("minimal_mode", False))  # D2
        self._window_icon_applied = False
        self._window_icon_handles = []
        self._window_icon_path = _vis.get("window_icon")
        self._frame_counter = 0

        self.o3d = o3d
        self.gui = gui
        self.rendering = rendering
        try:
            self.o3d.utility.set_verbosity_level(self.o3d.utility.VerbosityLevel.Error)
        except Exception:
            pass
        self.map_size = map_size
        self.app = self.gui.Application.instance
        self.app.initialize()
        try:
            if os.name == "nt":
                ctypes.windll.shell32.SetCurrentProcessExplicitAppUserModelID("AirCombat")
        except Exception:
            pass
        width, height = 1540, 1020
        if os.name == "nt":
            metrics = ctypes.windll.user32.GetSystemMetrics
            width, height = min(width, int(metrics(0)*.94)), min(height, int(metrics(1)*.87))
        self.window = self.app.create_window("AirCombat", width, height)
        self.scene_widget = self.gui.SceneWidget()
        self.scene_widget.scene = self.rendering.Open3DScene(self.window.renderer)
        self.scene = self.scene_widget.scene   # S8a：别名，光照/阴影/天空从这里设置
        self.window.add_child(self.scene_widget)
        self._apply_map_lighting()

        self.drone_geoms = {}          # Last uploaded pose per aircraft
        self._drone_templates = {}
        self._drone_yaw = {}           # 无人机几何体当前朝向（弧度）
        self._base_indicator_info = None  # 基地指示箭头的基准位置/浮动参数
        self._radar_indicator_info = {}   # 雷达绿色箭头的基准位置/浮动参数
        self.active_effects = {}
        self._effect_pool = None
        self._effect_handled = set()   # 已经创建过特效的无人机名称（避免重复创建）
        self._explosion_frames_loaded = False
        self._explosion_frames = None
        self._explosion_texture = None

        self.paused = False
        self.current_map = "city"
        self._round_over = False
        self.requested_map = None
        self._cmd_queue = []
        self._last_drones = []
        self._last_health = 0.
        self._history = FlightHistory(30, 0)
        self._replay_fleet = None
        self.navigation_stats = {}
        self._observer = Observer()
        self._pick_start = None
        self._ui = Cockpit(self)
        self._cmd_edit = self._ui.editor

        # FPS 追踪
        self._fps_frame_count = 0
        self._fps_accum_time = 0.0
        self._fps_current = 0.0
        self._sim_elapsed = 0.0

        self.is_open = True

        self.show_paths = False   # True=显示避障路径, False=不显示
        self.static_objects_added = False      # 静态物体是否已添加
        self.dynamic_geometries = set()        # 存储动态几何体的名称
        self.map_initialized = False           # 地图是否已初始化（用于首次更新时添加建筑）

        self.obj_model_path = obj_model_path
        self.city_mesh = None

        self._config = None                # S8b-4d：合并后的配置（由 main 注入）
        self.background = None             # S8-0：load_background 的结果
        self._pending_radars = []          # 雷达对象（HUD 计数与渲染共用）
        self._radar_render_enabled = True  # render=false 时只显示 HUD 不建几何体
        self.map_data_initialized = False   # 地图数据是否已生成
        self.buildings = None               # 建筑列表
        self.map_grid = None                # 障碍物网格对象

        self.offensive_types = {"AttackDrone", "TankDrone", "AntiRadiationDrone"}
        self.drone_color_map = {
            "AttackDrone": (0.65, 0.2, 0.85),
            "TankDrone": (1.0, 0.85, 0.1),
            "AntiRadiationDrone": (0.9, 0.15, 0.3),
            "ScoutDrone": (0.2, 0.8, 0.2),
            "InterceptorDrone": (0.2, 0.8, 0.95),
        }

        # Set up camera
        bounds = self.o3d.geometry.AxisAlignedBoundingBox(
            np.array([-1000, -1000, -100], dtype=np.float64),
            np.array([1000, 1000, 100], dtype=np.float64),
        )
        center = np.array([0.0, 0.0, 0.0], dtype=np.float32)
        self.scene_widget.setup_camera(45.0, bounds, center)
        self.scene_widget.set_view_controls(self.gui.SceneWidget.Controls.ROTATE_CAMERA)
        self._reset_camera()

    def _apply_map_lighting(self):
        """Use the same soft sunlight and sky fill on startup, restart and map changes."""
        try:
            sun_dir = np.array([-0.35, -0.5, -0.8], dtype=np.float32)
            sun_color = np.array([1.0, 0.96, 0.90], dtype=np.float32)
            bg_color = np.array([0.165, 0.21, 0.265, 1.0], dtype=np.float32)
            self.scene.set_lighting(self.scene.SOFT_SHADOWS, sun_dir)
            self.scene.scene.enable_sun_light(True)
            self.scene.scene.set_sun_light(sun_dir, sun_color, 65000.0)
            # Set the environment *after* the shadow preset, which changes it.
            self.scene.scene.enable_indirect_light(True)
            self.scene.scene.set_indirect_light_intensity(52000.0)
            self.scene.set_background(bg_color)
            self.scene.show_skybox(False)
        except Exception as exc:
            LOGGER.warning("[Visual] lighting setup failed: %s", exc)

    def _mouse_callback(self, event):
        if not self.is_open:
            return self.gui.SceneWidget.EventCallbackResult.IGNORED
        if self._ui.hover:
            self._ui.hover = None
            self._ui.render()
        mouse = self.gui.MouseEvent.Type
        button = self.gui.MouseButton
        observer = self._observer
        if event.type == mouse.BUTTON_DOWN:
            self.window.set_focus_widget(self.scene_widget)
            self._pick_start = None
            if event.is_button_down(button.RIGHT):
                self._reset_camera()
                return self.gui.SceneWidget.EventCallbackResult.CONSUMED
            if event.is_button_down(button.LEFT):
                self._pick_start = self._last_drag = (event.x, event.y)
        elif event.type == mouse.BUTTON_UP and self._pick_start:
            start, self._pick_start = self._pick_start, None
            scale = self._ui.layout.scale if self._ui.layout else 1.
            if math.dist(start, (event.x, event.y)) < 4*scale:
                rect = self.scene_widget.frame
                drones = self._last_drones if self._replay_fleet is None else self._replay_fleet
                name = observer.pick(drones, self.scene.camera, rect.width, rect.height,
                                     event.x-rect.x, event.y-rect.y, 10*scale)
                if name:
                    self._observe("watch/"+name)
        elif event.type in (mouse.DRAG, mouse.WHEEL):
            if observer.name:
                if event.type == mouse.WHEEL:
                    observer.zoom(event.wheel_dy)
                elif self._pick_start:
                    x, y = self._last_drag
                    observer.orbit(event.x-x, event.y-y)
                    self._last_drag = (event.x, event.y)
                self._follow_view(self._last_drones if self._replay_fleet is None else self._replay_fleet,
                                  snap=True)
                return self.gui.SceneWidget.EventCallbackResult.CONSUMED
            self._camera_mode = None
        return self.gui.SceneWidget.EventCallbackResult.IGNORED

    def _feedback(self, text):
        self._ui.feedback = text
        self._ui.render()

    def _paste_into_edit(self):
        text = (self._read_clipboard() or "").replace("\n", " ").replace("\r", " ").strip()
        if text:
            self._cmd_edit.text_value = text
            self.window.set_focus_widget(self._cmd_edit)
        else:
            self._feedback("Clipboard unavailable")

    def _read_clipboard(self) -> str:
        """跨平台读剪贴板；全部失败返回 ""（每命令 2s 超时，异常吞掉）。"""
        for cmd in (["wl-paste", "-n"],
                    ["xclip", "-o", "-selection", "clipboard"],
                    ["xsel", "-ob"],
                    ["pbpaste"]):
            try:
                out = subprocess.run(cmd, capture_output=True, text=True, timeout=2)
                if out.returncode == 0 and out.stdout.strip():
                    return out.stdout
            except Exception:
                continue
        try:   # tkinter 兜底
            import tkinter
            root = tkinter.Tk()
            root.withdraw()
            text = root.clipboard_get()
            root.destroy()
            return text or ""
        except Exception:
            return ""

    def _on_window_key(self, event):
        """Handle shortcuts once, outside the native command editor."""
        if not self.is_open or event.type != self.gui.KeyEvent.Type.DOWN:
            return False
        keys = self.gui.KeyName
        if self._ui.console:
            if event.key == keys.ESCAPE:
                self._ui.activate("console")
                return True
            return False
        review = self._history.cursor is not None
        if event.key in (keys.LEFT, keys.RIGHT) and (review or self.paused or self._round_over):
            self._cmd_queue.append("previous" if event.key == keys.LEFT else "next")
            return True
        if getattr(event, "is_repeat", False):
            return False
        if event.key == keys.F or (event.key == keys.ESCAPE and self._observer.name):
            self._observe("follow")
        elif event.key in (keys.P, keys.SPACE):
            if review:
                self._cmd_queue.append("hold" if self._history.playing else "play")
            elif not self._round_over and not self.requested_map:
                self._cmd_queue.append("resume" if self.paused else "pause")
        elif event.key == keys.B or (review and event.key == keys.ESCAPE):
            self._ui.activate("review")
        elif event.key == keys.R:
            self._reset_camera()
        elif event.key == keys.T:
            self._cmd_queue.append("paths")
        else:
            return False
        return True

    def open_window(self):
        self._prepare_render_assets()
        try:   # S8b-4j：只环绕、不滚转（保持上方向）
            self.scene_widget.set_view_controls(
                self.gui.SceneWidget.Controls.ROTATE_CAMERA_SPHERE)
        except Exception as exc:
            print(f"[Visual] camera controls not applied: {exc}")
        self.scene_widget.set_on_mouse(self._mouse_callback)
        self.window.set_on_key(self._on_window_key)
        self.window.set_on_layout(self._on_layout)
        self.window.set_on_close(self._on_close)
        # Set the native icon before the taskbar button is created; doing it
        # after show() leaves the taskbar button on Python's default icon.
        self._apply_window_icon()
        self.window.show(True)
        self._apply_window_icon()

    def _on_close(self):
        # Drop the Python handles before the window destroys its renderer.
        # The native widget remains owned by the window until this callback returns.
        self.is_open = False
        self.scene = None
        self.scene_widget = None
        self._cmd_edit = self._ui = None
        return True

    def _apply_window_icon(self):
        """Set the native Win32 title-bar/taskbar icon (Open3D has no API)."""
        if self._window_icon_applied or os.name != "nt" or not self._window_icon_path:
            return
        try:
            p = Path(str(self._window_icon_path))
            if not p.is_absolute():
                p = Path(__file__).resolve().parents[1] / p
            if not p.exists():
                LOGGER.warning("window icon not found: %s", p)
                self._window_icon_applied = True
                return

            user32 = ctypes.windll.user32
            user32.FindWindowW.argtypes = [ctypes.c_wchar_p, ctypes.c_wchar_p]
            user32.FindWindowW.restype = ctypes.c_void_p
            hwnd = user32.FindWindowW(None, "AirCombat")
            if not hwnd:
                return

            user32.LoadImageW.argtypes = [
                ctypes.c_void_p, ctypes.c_wchar_p, ctypes.c_uint,
                ctypes.c_int, ctypes.c_int, ctypes.c_uint,
            ]
            user32.LoadImageW.restype = ctypes.c_void_p
            IMAGE_ICON = 1
            LR_LOADFROMFILE = 0x00000010
            LR_DEFAULTSIZE = 0x00000040
            hicon = user32.LoadImageW(
                None, str(p), IMAGE_ICON, 0, 0,
                LR_LOADFROMFILE | LR_DEFAULTSIZE,
            )
            if not hicon:
                LOGGER.warning("failed to load window icon: %s", p)
                self._window_icon_applied = True
                return

            user32.SendMessageW.argtypes = [
                ctypes.c_void_p, ctypes.c_uint, ctypes.c_void_p, ctypes.c_void_p
            ]
            WM_SETICON = 0x0080
            ICON_SMALL = 0
            ICON_BIG = 1
            user32.SendMessageW(hwnd, WM_SETICON, ICON_SMALL, hicon)
            user32.SendMessageW(hwnd, WM_SETICON, ICON_BIG, hicon)
            try:
                user32.SetClassLongPtrW.argtypes = [
                    ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p
                ]
                user32.SetClassLongPtrW(hwnd, -14, hicon)  # GCLP_HICON
                user32.SetClassLongPtrW(hwnd, -34, hicon)  # GCLP_HICONSM
            except Exception:
                pass
            self._window_icon_handles.append(hicon)
            self._window_icon_applied = True
        except Exception:
            LOGGER.exception("window icon setup failed")

    def _add_ground_plane(self):
        # S8b-4k：模型自带地面时可跳过灰板
        mode = "plane"
        try:
            mode = str(((self._config or {}).get("visual") or {}).get("ground_mode", "plane") or "plane").lower()
        except Exception:
            mode = "plane"
        _bg = getattr(self, "background", None)
        _has_ground = bool(getattr(_bg, "has_ground", False)) if _bg is not None else False
        if mode == "none":
            LOGGER.warning("[Ground] ground_mode=none, skip plane")
            return
        if mode == "model" or (mode == "auto" and _has_ground):
            LOGGER.warning("[Ground] skip plane: model has ground")
            return
        # S8b-4i：地面 = 背景 mesh 的 XY bbox + 30 m/边，居中于 bbox，且不超过地图尺寸
        if self.city_mesh is not None:
            bb = self.city_mesh.get_axis_aligned_bounding_box()
            size_x = float(bb.max_bound[0] - bb.min_bound[0]) + 60.0
            size_y = float(bb.max_bound[1] - bb.min_bound[1]) + 60.0
            cx = float(bb.min_bound[0] + bb.max_bound[0]) / 2.0
            cy = float(bb.min_bound[1] + bb.max_bound[1]) / 2.0
        else:
            size_x = float(self.map_size[0])
            size_y = float(self.map_size[1])
            cx, cy = 0.0, 0.0
        size_x = min(float(self.map_size[0]), size_x)
        size_y = min(float(self.map_size[1]), size_y)
        ground = self.o3d.geometry.TriangleMesh.create_box(
            width=size_x,
            height=size_y,
            depth=0.1,
        )
        try:
            _vis = (self._config or {}).get("visual") or {}
            if str(_vis.get("ground_mode", "plane") or "plane").lower() != "plane":
                _bgz = getattr(self.background, "ground_z", None)
                ground_z = float(_bgz) if _bgz is not None else float(_vis.get("ground_z") or 0.0)
            else:
                ground_z = float(_vis.get("ground_z") or 0.0)
        except Exception:
            ground_z = 0.0
        ground.translate([cx - size_x / 2, cy - size_y / 2, ground_z - 0.1])
        ground.compute_vertex_normals()
        ground.paint_uniform_color((0.78, 0.78, 0.78))
        material = self.rendering.MaterialRecord()
        material.base_color = (0.78, 0.78, 0.78, 0.95)
        self.scene_widget.scene.add_geometry("ground_plane", ground, material)

    def _add_static_objects(self, base_position):  #只在首次更新时添加静态物体（坐标轴、地面、基地模型、建筑）
        # 原点坐标轴默认关闭；需要调试坐标系时在 config.yaml 打开 visual.show_origin_axes
        _vis = (self._config or {}).get("visual") or {}
        if bool(_vis.get("show_origin_axes", False)):
            coord_frame = self.o3d.geometry.TriangleMesh.create_coordinate_frame(size=60.0)
            coord_frame.compute_vertex_normals()
            self.scene_widget.scene.add_geometry(
                "coord_frame", coord_frame, self.rendering.MaterialRecord()
            )
        # 地面
        self._add_ground_plane()
        # 水面（S8b-5，与地面同批）
        self._add_water_plane()
        # 基地模型
        self._add_base_model(base_position)
        # 基地正上方的红色朝下三角箭头
        self._add_base_indicator(base_position)
        #添加建筑物
        self._add_buildings()
        # 地形封底（S8b-6b，纯渲染）
        self._add_terrain_skirt()
        # 地面雷达（首帧一次性创建；render=false 时内部直接返回）
        self._add_radars()

        self.static_objects_added = True

    def _add_base_model(self, base_position):
        """优先加载 tent 基地资产；失败时回退原来的灰色基座模型。"""
        from Visual.render_utils import load_base_asset_mesh

        _vis = (self._config or {}).get("visual") or {}
        _asset = _vis.get("base_asset")
        base_mesh = None
        if _asset:
            try:
                base_mesh = load_base_asset_mesh(
                    _asset,
                    target_span=float(_vis.get("base_asset_span", 25.0) or 25.0),
                    color=_vis.get("base_asset_color", (0.55, 0.50, 0.38)),
                )
                yaw = np.deg2rad(float(_vis.get("base_asset_yaw", 0.0) or 0.0))
                if abs(yaw) > 1e-9:
                    base_mesh.rotate(
                        np.array([[np.cos(yaw), -np.sin(yaw), 0.0],
                                  [np.sin(yaw),  np.cos(yaw), 0.0],
                                  [0.0, 0.0, 1.0]]),
                        center=(0.0, 0.0, 0.0),
                    )
                base_mesh.translate(base_position)
            except Exception:
                LOGGER.exception("base asset failed; using procedural base")
                base_mesh = None
        if base_mesh is None:
            base_mesh = create_guts_base_mesh(base_position)

        material = self.rendering.MaterialRecord()
        material.shader = 'defaultLit'
        self.scene_widget.scene.add_geometry("base_model", base_mesh, material)

    def _make_indicator_prism(self, radius=4.5, length=9.0, thickness=3.0):
        """朝下的三角棱柱，局部原点在尖头，底面在 z=length。"""
        r = max(0.5, float(radius))
        h = max(1.0, float(length))
        d = max(0.2, float(thickness))
        verts = [
            [-r, -d / 2.0, h], [r, -d / 2.0, h], [0.0, -d / 2.0, 0.0],
            [-r,  d / 2.0, h], [r,  d / 2.0, h], [0.0,  d / 2.0, 0.0],
        ]
        faces = [
            [0, 2, 1], [3, 5, 4],
            [0, 1, 4], [0, 4, 3],
            [1, 2, 5], [1, 5, 4],
            [2, 0, 3], [2, 3, 5],
        ]
        mesh = self.o3d.geometry.TriangleMesh()
        mesh.vertices = self.o3d.utility.Vector3dVector(np.asarray(verts, dtype=np.float64))
        mesh.triangles = self.o3d.utility.Vector3iVector(np.asarray(faces, dtype=np.int32))
        mesh.compute_vertex_normals()
        return mesh

    def _add_base_indicator(self, base_position):
        """在基地正上方画一个朝下的红色三角棱柱箭头。"""
        _vis = (self._config or {}).get("visual") or {}
        if not bool(_vis.get("base_indicator", True)):
            return
        gap = float(_vis.get("base_indicator_height", 30.0) or 30.0)
        mesh = self._make_indicator_prism(
            radius=_vis.get("base_indicator_radius", 4.5),
            length=_vis.get("base_indicator_length", 9.0),
            thickness=_vis.get("base_indicator_thickness", 3.0),
        )
        mesh.paint_uniform_color((1.0, 0.02, 0.02))
        mesh.compute_vertex_normals()
        material = self.rendering.MaterialRecord()
        material.shader = 'defaultLit'
        material.base_color = (1.0, 0.02, 0.02, 1.0)
        self._add_moving_geometry("base_indicator", mesh, material)
        self._base_indicator_info = {
            "base": [float(base_position[0]), float(base_position[1]), float(base_position[2])],
            "height": gap,
            "bob": bool(_vis.get("base_indicator_bob", True)),
            "amplitude": max(0.0, float(_vis.get("base_indicator_bob_amplitude", 2.5) or 2.5)),
            "period": max(0.25, float(_vis.get("base_indicator_bob_period", 2.0) or 2.0)),
        }
        self._update_base_indicator()

    @property
    def _display_time(self):
        frame = self._history.frame
        return frame.elapsed if frame is not None else self._sim_elapsed

    def _update_base_indicator(self):
        """让基地箭头围绕基准高度做上下浮动。"""
        info = getattr(self, "_base_indicator_info", None)
        if info is None:
            return
        offset = 0.0
        if info["bob"]:
            t = self._display_time
            offset = info["amplitude"] * float(np.sin(
                2.0 * np.pi * t / info["period"]
            ))
        mat = np.eye(4, dtype=np.float64)
        mat[:3, 3] = [
            info["base"][0],
            info["base"][1],
            info["base"][2] + info["height"] + offset,
        ]
        try:
            self.scene_widget.scene.set_geometry_transform("base_indicator", mat)
        except Exception:
            pass


    def _get_explosion_frames(self):
        """懒加载 timeframe_explosion 的 12 个静态层。"""
        if self._explosion_frames_loaded:
            return self._explosion_frames
        self._explosion_frames_loaded = True
        _vis = (self._config or {}).get("visual") or {}
        asset = _vis.get("explosion_asset")
        if not asset:
            LOGGER.warning("explosion_asset is not configured; explosion effect disabled")
            return None
        try:
            self._explosion_frames, self._explosion_texture = load_explosion_frames(
                asset,
                target_span=float(_vis.get("explosion_span", 12.0) or 12.0),
                max_triangles=int(_vis.get("explosion_max_triangles", 2500) or 2500),
            )
            LOGGER.info("explosion frames loaded: %d from %s (texture=%s)",
                           len(self._explosion_frames or []), asset,
                           self._explosion_texture is not None)
        except Exception:
            LOGGER.exception("explosion frame asset failed; explosion effect disabled")
            self._explosion_frames = None
            self._explosion_texture = None
        return self._explosion_frames

    def _prepare_render_assets(self):
        """Decode CPU meshes once before the simulation starts, never on a hit."""
        if self.minimal_mode:
            return
        for kind in self.drone_color_map:
            self._drone_template(kind)
        cfg = (self._config or {}).get("visual", {})
        frames = self._get_explosion_frames()
        if frames:
            interval = max(.02, float(cfg.get("explosion_frame_interval", .25) or .25))
            self._effect_duration = max(.2, float(cfg.get("explosion_duration") or interval * len(frames)))
            material = self.rendering.MaterialRecord()
            material.shader = "defaultUnlit"
            if self._explosion_texture is not None:
                material.albedo_img = self._explosion_texture
            else:
                material.base_color = tuple(cfg.get("explosion_color", (1., .35, .08))[:3]) + (1.,)
            self._effect_pool = ExplosionPool(frames, material, interval)

    def _update_effects(self, drones, now):
        if self._effect_pool is None:
            return
        floor = float((self._config or {}).get("visual", {}).get("ground_z") or 0.) + .5
        dead = set()
        for drone in drones:
            if drone.destroyed:
                dead.add(drone.name)
                if drone.name not in self._effect_handled:
                    x, y, z = drone.position
                    self.active_effects[drone.name] = Explosion(now, (x, y, max(z, floor)))
        self._effect_handled = dead
        for name, event in list(self.active_effects.items()):
            if now - event.start >= self._effect_duration:
                del self.active_effects[name]
        self._effect_pool.draw(self, self.active_effects.values(), now)

    def set_radars(self, radars, render=True):
        """登记雷达；render=False 时只更新 HUD 计数，不建几何体。"""
        self._pending_radars = list(radars or [])
        self._radar_render_enabled = bool(render)

    # 兼容旧调用名
    def add_radars(self, radars):
        self.set_radars(radars)

    def _make_radar_mesh(self, size=8.0, height=24.0):
        """手写四棱锥（底边半径 size、高 height）；不用 create_cone(resolution=4)。"""
        o3d = self.o3d
        s_, h_ = float(size), float(height)
        verts = [
            [-s_, -s_, 0.0], [s_, -s_, 0.0], [s_, s_, 0.0], [-s_, s_, 0.0],
            [0.0, 0.0, h_],
        ]
        faces = [[0, 1, 2], [0, 2, 3], [0, 1, 4], [1, 2, 4], [2, 3, 4], [3, 0, 4]]
        mesh = o3d.geometry.TriangleMesh()
        mesh.vertices = o3d.utility.Vector3dVector(verts)
        mesh.triangles = o3d.utility.Vector3iVector(faces)
        mesh.remove_duplicated_vertices()
        mesh.remove_degenerate_triangles()
        mesh.compute_vertex_normals()
        mesh.paint_uniform_color((0.95, 0.10, 0.10))
        return mesh

    def _add_radars(self):
        """首帧把已登记的雷达逐座加入场景（S9b-3：通过可见性切换支持回放）。"""
        radars = getattr(self, "_pending_radars", None)
        if not radars or not getattr(self, "_radar_render_enabled", True):
            return
        try:
            from Visual.render_utils import load_base_asset_mesh

            _radar_cfg = (self._config or {}).get("radar") or {}
            _asset = _radar_cfg.get("asset")
            _span = float(_radar_cfg.get("asset_span", 12.0) or 12.0)
            _yaw = np.deg2rad(float(_radar_cfg.get("asset_yaw", 0.0) or 0.0))
            _color = tuple(_radar_cfg.get("asset_color", (0.82, 0.16, 0.12)))
            _using_asset = bool(_asset)
            self._visible_radars = {str(r.name) for r in radars}
            self._radar_cone_names = {}
            self._radar_indicator_info = {}
            for radar in radars:
                mesh = None
                if _using_asset:
                    try:
                        mesh = load_base_asset_mesh(_asset, target_span=_span, color=_color)
                        if abs(_yaw) > 1e-9:
                            mesh.rotate(
                                np.array([[np.cos(_yaw), -np.sin(_yaw), 0.0],
                                          [np.sin(_yaw),  np.cos(_yaw), 0.0],
                                          [0.0, 0.0, 1.0]]),
                                center=(0.0, 0.0, 0.0),
                            )
                        mesh.translate([
                            float(radar.position[0]),
                            float(radar.position[1]),
                            float(radar.position[2]) if len(radar.position) > 2 else 0.0,
                        ])
                    except Exception:
                        LOGGER.exception("radar dish asset failed; using cone fallback")
                        mesh = None
                if mesh is None:
                    mesh = self._make_radar_mesh(
                        size=float(getattr(radar, "size", 8.0)), height=24.0
                    )
                    mesh.translate([
                        float(radar.position[0]),
                        float(radar.position[1]),
                        float(radar.position[2]) if len(radar.position) > 2 else 0.0,
                    ])
                    mesh_color = (0.95, 0.10, 0.10)
                else:
                    mesh_color = _color
                mesh.compute_vertex_normals()
                material = self.rendering.MaterialRecord()
                material.shader = "defaultLit"
                material.base_color = tuple(mesh_color[:3]) + (1.0,)
                gname = f"radar_cone_{radar.name}"
                self.scene_widget.scene.add_geometry(gname, mesh, material)
                self._radar_cone_names[str(radar.name)] = gname

                if bool(_radar_cfg.get("indicator", True)):
                    arrow = self._make_indicator_prism(
                        radius=_radar_cfg.get("indicator_radius", 2.5),
                        length=_radar_cfg.get("indicator_length", 5.0),
                        thickness=_radar_cfg.get("indicator_thickness", 1.6),
                    )
                    arrow_color = tuple(_radar_cfg.get(
                        "indicator_color", (0.15, 0.95, 0.30)
                    ))
                    arrow.paint_uniform_color(arrow_color)
                    arrow.compute_vertex_normals()
                    arrow_material = self.rendering.MaterialRecord()
                    arrow_material.shader = "defaultLit"
                    arrow_material.base_color = tuple(arrow_color[:3]) + (1.0,)
                    aname = f"radar_arrow_{radar.name}"
                    self._add_moving_geometry(aname, arrow, arrow_material)
                    self._radar_indicator_info[str(radar.name)] = {
                        "base": [float(radar.position[0]), float(radar.position[1]),
                                 float(radar.position[2]) if len(radar.position) > 2 else 0.0],
                        "height": float(_radar_cfg.get("indicator_height", 16.0) or 16.0),
                        "bob": bool(_radar_cfg.get("indicator_bob", True)),
                        "amplitude": max(0.0, float(_radar_cfg.get(
                            "indicator_bob_amplitude", 1.2) or 1.2)),
                        "period": max(0.25, float(_radar_cfg.get(
                            "indicator_bob_period", 1.8) or 1.8)),
                        "phase": (len(self._radar_indicator_info) * 0.9),
                    }
            _label = "雷达碟" if _using_asset else "红色四棱锥"
            self._update_radar_indicators()
            print(f"[Radar] 显示 {len(radars)} 座地面雷达（{_label}）")
        except Exception as exc:
            print(f"[Radar] 雷达渲染失败（不影响仿真）: {exc}")

    def _update_radar_indicators(self):
        """让每座雷达上方的绿色三角棱柱上下浮动。"""
        info_map = getattr(self, "_radar_indicator_info", None)
        if not info_map:
            return
        t = self._display_time
        for rname, info in info_map.items():
            if rname not in self._visible_radars:
                continue
            offset = 0.0
            if info["bob"]:
                offset = info["amplitude"] * float(np.sin(
                    2.0 * np.pi * (t + info.get("phase", 0.0)) / info["period"]
                ))
            mat = np.eye(4, dtype=np.float64)
            mat[:3, 3] = [
                info["base"][0],
                info["base"][1],
                info["base"][2] + info["height"] + offset,
            ]
            try:
                self.scene_widget.scene.set_geometry_transform(
                    f"radar_arrow_{rname}", mat
                )
            except Exception:
                pass

    def _sync_radar_geoms(self, sites=None):
        """Hide offline sites without discarding a model needed when rewinding."""
        names = getattr(self, "_radar_cone_names", None)
        if not names:
            return
        active = {str(r.name) for r in (self._pending_radars if sites is None else sites) if r.is_alive()}
        for name in self._visible_radars ^ active:
            if name in names:
                self.scene.show_geometry(names[name], name in active)
                if name in self._radar_indicator_info:
                    self.scene.show_geometry(f"radar_arrow_{name}", name in active)
        self._visible_radars = active

    def _add_water_plane(self):
        """S8b-5：visual.water 为 true 时加水面（默认 extent*1.5，z=water_level）。"""
        vis = (self._config or {}).get("visual") or {}
        if not vis.get("water"):
            return
        try:
            size = float(vis.get("water_extent") or (float(vis.get("background_extent", 1000.0)) * 1.5))
            level = float(vis.get("water_level", 0.0) or 0.0)
        except Exception:
            return
        water = self.o3d.geometry.TriangleMesh.create_box(width=size, height=size, depth=0.1)
        water.translate([-size / 2, -size / 2, level - 0.1])
        water.compute_vertex_normals()
        material = self.rendering.MaterialRecord()
        material.shader = "defaultLit"
        material.base_color = (0.10, 0.35, 0.55, 0.85)
        self.scene_widget.scene.add_geometry("water_plane", water, material)
        LOGGER.warning("[Water] plane %.0fx%.0f at z=%.2f", size, size, level)

    def _add_terrain_skirt(self):
        """S8b-6b：给开放地形壳加边界侧壁（纯渲染，不进 MapGrid/仿真）。"""
        vis = (self._config or {}).get("visual") or {}
        if not vis.get("terrain_skirt"):
            return
        mesh = self.city_mesh
        if mesh is None:
            return
        try:
            # 先焊接重复顶点，否则未焊接的 glb 会把几乎所有边都当成边界
            welded = self.o3d.geometry.TriangleMesh(mesh)
            welded.remove_duplicated_vertices()
            welded.remove_duplicated_triangles()
            verts = np.asarray(welded.vertices)
            tris = np.asarray(welded.triangles)
            if len(tris) == 0:
                return
            edges = np.vstack([tris[:, [0, 1]], tris[:, [1, 2]], tris[:, [2, 0]]])
            edges = np.sort(edges, axis=1)
            uniq, counts = np.unique(edges, axis=0, return_counts=True)
            boundary = uniq[counts == 1]
            water = float(vis.get("water_level", 0.0) or 0.0)
            bottom = water - 2.0
            vmap, new_verts, faces = {}, [], []

            def _vid(x, y, z):
                key = (round(float(x), 3), round(float(y), 3), round(float(z), 3))
                idx = vmap.get(key)
                if idx is None:
                    idx = len(new_verts)
                    vmap[key] = idx
                    new_verts.append([float(x), float(y), float(z)])
                return idx

            for a, b in boundary:
                pa, pb = verts[a], verts[b]
                if float(pa[2]) <= water and float(pb[2]) <= water:
                    continue
                i0 = _vid(pa[0], pa[1], pa[2])
                i1 = _vid(pb[0], pb[1], pb[2])
                i2 = _vid(pb[0], pb[1], bottom)
                i3 = _vid(pa[0], pa[1], bottom)
                faces.append([i0, i1, i2])
                faces.append([i0, i2, i3])
            if not faces:
                return
            skirt = self.o3d.geometry.TriangleMesh()
            skirt.vertices = self.o3d.utility.Vector3dVector(np.asarray(new_verts))
            skirt.triangles = self.o3d.utility.Vector3iVector(np.asarray(faces))
            skirt.compute_vertex_normals()
            skirt.paint_uniform_color((0.35, 0.33, 0.30))
            material = self.rendering.MaterialRecord()
            material.shader = "defaultLit"
            material.base_color = (0.35, 0.33, 0.30, 1.0)
            self.scene_widget.scene.add_geometry("terrain_skirt", skirt, material)
            LOGGER.warning("[Terrain] skirt edges=%d", len(boundary))
        except Exception as exc:
            LOGGER.warning("[Terrain] skirt failed: %s", exc)

    def _add_buildings(self):
        bg = getattr(self, "background", None)
        if bg is not None and getattr(bg, "model", None) is not None:
            try:   # S8-0：model 后端保留材质
                self.scene_widget.scene.add_model("city_buildings", bg.model)
                return
            except Exception as exc:
                LOGGER.warning("[Map] add_model failed, fallback to mesh: %s", exc)
        if self.city_mesh is not None:
            material = self.rendering.MaterialRecord()
            material.shader = 'defaultLit'
            material.base_color = (0.7, 0.7, 0.7, 1.0)
            self.scene_widget.scene.add_geometry("city_buildings", self.city_mesh, material)
            LOGGER.warning("[Map] 显示 OBJ 城市模型")
        elif self.buildings is not None:
            combined = self.o3d.geometry.TriangleMesh()
            for center, size in self.buildings:
                cx, cy, cz = center
                sx, sy, sz = size
                box = self.o3d.geometry.TriangleMesh.create_box(width=sx, height=sy, depth=sz)
                box.translate([cx - sx/2, cy - sy/2, cz - sz/2])
                box.paint_uniform_color((0.8, 0.8, 0.8))
                combined += box
            combined.compute_vertex_normals()
            material = self.rendering.MaterialRecord()
            material.shader = 'defaultLit'
            material.base_color = (0.8, 0.8, 0.8, 0.92)
            self.scene_widget.scene.add_geometry("city_buildings", combined, material)
            LOGGER.warning("[Map] 显示随机建筑: %d 个立方体", len(self.buildings))
            
    def set_config(self, config) -> None:
        """由 main 注入合并后的配置（含 AIRCOMBAT_SCENE 覆盖），S8b-4d。"""
        self._config = config
        sim = config.get("simulation", {})
        self._history = FlightHistory(sim.get("fps", 30), sim.get("replay_seconds", 10))
        self._replay_fleet = None
        self.navigation_stats = {}
        self.current_map = (config.get("scene") or {}).get("name", "city")
        if hasattr(self, "_ui"):
            self._ui.feedback = ""
            self._ui.next_update = 0.
            self.window.set_needs_layout()
        self._reset_camera()
        self._refresh_map_controls()

    def _refresh_map_controls(self, error=False):
        self._ui.failed = error
        self._ui.render()

    def _request_map(self, name, restart=False):
        if self.requested_map or (name == self.current_map and not restart):
            return
        self.requested_map = name
        self._refresh_map_controls()
        self.window.post_redraw()

    def round_finished(self):
        self._round_over = True
        self._sample_displayed()
        self._refresh_map_controls()
        self.window.post_redraw()

    def map_failed(self):
        self.requested_map = None
        self._refresh_map_controls(error=True)
        self.window.post_redraw()

    def replace_map(self, config, background):
        """Called between rounds on the UI thread. Keep camera widget and user toggles."""
        self.scene.clear_geometry()
        self._apply_map_lighting()
        self.drone_geoms.clear()
        self._drone_yaw.clear()
        self._drone_templates = {}
        self.dynamic_geometries.clear()
        self.active_effects.clear()
        self._effect_pool = None
        self._explosion_frames_loaded = False
        self._effect_handled.clear()
        self._base_indicator_info = None
        self._pending_radars = []
        self._radar_indicator_info.clear()
        self._visible_radars = set()
        self._radar_cone_names = {}
        self._last_drones = []
        self._observer = Observer()
        self._pick_start = None
        self._frame_counter = self._fps_frame_count = 0
        self._fps_accum_time = self._fps_current = self._sim_elapsed = 0.
        if hasattr(self, "_last_fps_tick"):
            del self._last_fps_tick
        self.background = background
        self.city_mesh, self.map_grid = background.mesh, background.grid
        self.map_size = (config["map"]["width"], config["map"]["height"])
        self.buildings = None
        self.map_initialized = self.map_data_initialized = True
        self.static_objects_added = False
        self.requested_map = None
        if self._round_over:
            self.paused = False
        self._round_over = False
        self.set_config(config)
        if hasattr(self, 'rendering'):
            self._prepare_render_assets()
        self.window.post_redraw()

    def _init_map_data(self):
        if self.map_data_initialized:
            return
        _cfg = getattr(self, "_config", None)
        if _cfg is None:   # 兼容旧调用（未注入配置时读文件）
            try:
                _cfg = yaml.safe_load((Path(__file__).resolve().parents[1] / "config.yaml")
                                      .read_text(encoding="utf-8")) or {}
            except Exception:
                _cfg = {}
        try:
            from utils.background_loader import load_background
            bg = load_background(_cfg, path=self.obj_model_path)   # S8-0c：None 时读配置
            min_z = float(bg.mesh.get_min_bound()[2])
            if abs(min_z) > 0.5:
                raise RuntimeError(f"地图归一化未对齐：min_z={min_z:.2f}，期望 ±0.5 内")
            self.background = bg
            self.city_mesh = bg.mesh
            self.map_grid = bg.grid
            _vis = _cfg.get("visual", {}) or {}
            LOGGER.warning("[Map] backend=%s asset=%s extent=%s grid=%s occupied=%d",
                           bg.kind, _vis.get("background_asset"), _vis.get("background_extent"),
                           bg.grid.obstacle_grid.shape, int(bg.grid.obstacle_grid.sum()))
        except Exception as exc:
            LOGGER.warning("background load failed: %s; using random 5m buildings", exc)
            from utils.map_loader import generate_buildings
            self.buildings = generate_buildings()
            self.map_grid = MapGrid(self.buildings, cell_size=5.0)
        self.map_data_initialized = True

    def _on_layout(self, layout_context):
        if self.is_open and self._ui.resize() and self._camera_mode in ("top", "default"):
            self._reset_camera(overhead=self._camera_mode == "top")
        return self.gui.Widget.EventCallbackResult.HANDLED

    def process_commands(self) -> None:
        """Apply input at a frame boundary. A replay never advances the simulation."""
        while self._cmd_queue:
            self._execute_cmd(self._cmd_queue.pop(0))
            if not self.is_open:
                return
        if not self.is_open:
            return
        history = self._history
        if history.cursor is not None and (history.tick() or self._replay_fleet is None):
            fleet, hp = history.read(self.enable_trails)
            self._replay_fleet = fleet
            self._draw_fleet(fleet, True)
            self._show_recorded_world(history.frame)
            self._ui.sample(fleet, hp, force=not history.playing)
            self._ui.render()
            self.scene_widget.force_redraw()
        self.window.post_redraw()

    def _sample_displayed(self):
        if self._replay_fleet is not None:
            self._ui.sample(self._replay_fleet, self._history.frame.health, True)
        else:
            self._ui.sample(self._last_drones, self._last_health, True)

    def _show_recorded_world(self, frame):
        self._sync_radar_geoms(frame.radars if frame else self._pending_radars)
        self._update_base_indicator()
        self._update_radar_indicators()
        if self._effect_pool is not None:
            self._effect_pool.draw(self, frame.effects if frame else self.active_effects.values(),
                                   frame.elapsed if frame else self._sim_elapsed)

    def _review(self, head, arg):
        history = self._history
        entering = history.cursor is None
        if head in ("replay", "seek"):
            history.seek(float(arg or 5), head == "replay")
        elif head in ("previous", "next"):
            history.step(-1 if head == "previous" else 1)
        elif head == "scrub":
            history.select(round(float(arg)*(len(history.frames)-1)))
        elif head == "speed" and not entering:
            history.change_rate()
        elif head in ("play", "hold"):
            history.toggle()
        else:
            return "Open replay first"
        self.paused = True
        self._replay_fleet = None
        if entering:
            self.window.set_needs_layout()
        offset = (len(history.frames)-1-history.cursor)/history.fps
        return f"Replay -{offset:.2f}s | {history.rate:g}x | live / resume"

    def _end_replay(self):
        if self._history.cursor is None:
            return
        self._history.live()
        self._replay_fleet = None
        self._draw_fleet(self._last_drones, True, restore=True)
        self._show_recorded_world(None)
        self.window.set_needs_layout()
        self._sample_displayed()
        self.scene_widget.force_redraw()

    def _on_cmd_value_changed(self, text: str):
        if self.is_open and text.strip():
            self._cmd_queue.append(text.strip())
            self._cmd_edit.text_value = ""

    def _submit_cmd(self):
        self._on_cmd_value_changed(self._cmd_edit.text_value or "")

    def _execute_cmd(self, cmd: str) -> None:
        """在帧边界执行一条命令；未知/异常只回显，不抛。"""
        parts = cmd.split()
        head = parts[0].lower()
        arg = parts[1].lower() if len(parts) > 1 else None
        try:
            if head == "help":
                msg = "paths | trails | dashed | replay [s] | seek [s] | live | pause | resume | reset | stats | quit"
            elif head in ("replay", "seek", "previous", "next", "scrub", "play", "hold", "speed"):
                msg = self._review(head, arg)
            elif head == "live":
                self._end_replay()
                msg = "Current frame"
            elif head == "paths":
                self.show_paths = (not self.show_paths) if arg is None else (arg == "on")
                msg = f"paths {'on' if self.show_paths else 'off'}"
            elif head == "trails":
                self.enable_trails = (not self.enable_trails) if arg is None else (arg == "on")
                msg = f"trails {'on' if self.enable_trails else 'off'}"
            elif head == "dashed":
                self.enable_dashed_lines = (not self.enable_dashed_lines) if arg is None else (arg == "on")
                msg = f"dashed {'on' if self.enable_dashed_lines else 'off'}"
            elif head in ("pause", "resume") and self._round_over:
                msg = "Round over. Restart or select a map."
            elif head == "pause":
                self.paused = True
                if self._history.cursor is not None:
                    self._history.select(self._history.cursor)
                self._sample_displayed()
                self._refresh_map_controls()
                msg = "paused (time frozen)"
            elif head == "resume":
                self._end_replay()
                self.paused = False
                if hasattr(self, "_last_fps_tick"):
                    del self._last_fps_tick
                self._refresh_map_controls()
                msg = "running"
            elif head == "reset":
                self._reset_camera()
                msg = "camera reset"
            elif head == "stats":
                shown = self._last_drones if self._replay_fleet is None else self._replay_fleet
                active = [d for d in shown if not d.destroyed]
                paths = sum(1 for d in active if getattr(d, "_cbs_path", None))
                msg = (f"FPS={self._fps_current:.1f} frame={self._frame_counter} "
                       f"drones={len(active)} paths={paths} paused={self.paused}")
                if self.navigation_stats:
                    stats = self.navigation_stats
                    msg += (f" CBS={stats['cbs_groups']} reserved={stats['reservations']}"
                            f" holds={stats['holds']} stops={stats['stops']}")
                print(f"[Stats] {msg}")
            elif head == "quit":
                self.paused = False
                self.is_open = False
                return
            else:
                msg = f"unknown: {head}"
        except Exception as exc:      # 任何命令异常都只回显
            msg = f"error: {exc}"
        if head in ("paths", "trails", "dashed") and (self.paused or self._round_over):
            if self._history.cursor is not None:
                self._replay_fleet = None
            else:
                self._rebuild_lines(self._last_drones)
        self._feedback(msg)

    def _observe(self, key):
        """Choose only from the displayed frame, including during replay."""
        fleet = self._last_drones if self._replay_fleet is None else self._replay_fleet
        observer = self._observer
        if key == "overview" or (key == "follow" and observer.name):
            self._reset_camera()
            return
        if key.startswith("watch/"):
            name = key.split("/", 1)[1]
            if not any(d.name == name and not d.destroyed for d in fleet):
                return
            observer.select(name)
        else:
            observer.cycle(fleet, -1 if key == "watch_prev" else 1)
        if not observer.name:
            return
        self._camera_mode = "follow"
        self._follow_view(fleet, snap=True)
        self._sample_displayed()

    def _follow_view(self, fleet, *, snap=False):
        pose = self._observer.pose(fleet, self.map_grid, snap=snap)
        if pose is not None:
            self.scene_widget.look_at(*pose)
        self.scene_widget.force_redraw()

    def _reset_camera(self, overhead=False):
        if self._observer.name is not None:
            self._observer = Observer()
            self._sample_displayed()
        self._camera_mode = "top" if overhead else "default"
        # Keep the water plane and long axis of the ruined district in view.
        visual = (self._config or {}).get("visual", {})
        extent = float(visual.get("background_extent", max(self.map_size)))
        if visual.get("water"):
            extent = max(extent, float(visual.get("water_extent", extent)))
        axis, up = (.32, -.99, 1.33), (0., 0., 1.)
        center = np.array([12., -42., 20.], np.float32)
        aspect = 1.35
        if overhead:
            center[:2] = 0.
            axis, up, aspect = (0., 0., 1.52), (0., 1., 0.), 1.
            extent = max(extent, max(self.map_size))
        elif self.current_map == "ruined":
            axis = (.87, -.46, .91)
            center[:2] = (15., -12.)
        frame = self.scene_widget.frame
        if frame.width:
            extent *= max(1., .9 * aspect * frame.height / frame.width)
        eye = center + extent * np.asarray(axis, np.float32)
        self.scene_widget.look_at(center, eye, np.asarray(up, np.float32))

    def _color_for_type(self, drone_type: str):
        return self.drone_color_map.get(drone_type, (0.7, 0.7, 0.7))

    def _drone_color(self, drone: BaseDrone):
        return self._color_for_type(drone.drone_type)

    def _add_moving_geometry(self, name, geometry, material):
        """Keep moving objects and overlays out of the terrain shadow map."""
        self.scene.add_geometry(name, geometry, material)
        self.scene.scene.geometry_shadows(name, False, False)

    def _safe_add_dynamic_geometry(self, name: str, geometry, material) -> bool:
        """Add dynamic geometry defensively to avoid GUI crashes from invalid shapes."""
        if geometry is None:
            return False
        # 同名几何体重复添加时 Open3D 只打 WARNING 但不抛异常，
        # 会让 dynamic_geometries 与实际场景图不一致，这里显式拦截。
        if self.scene_widget.scene.has_geometry(name):
            return False
        try:
            self._add_moving_geometry(name, geometry, material)
            self.dynamic_geometries.add(name)
            return True
        except Exception as exc:
            print(f"[WARN] Skip geometry {name}: {exc}")
            return False

    def _rebuild_lines(self, drones):
        """Upload at most one geometry per overlay, independent of fleet size."""
        for name in self.dynamic_geometries:
            self.scene.remove_geometry(name)
        self.dynamic_geometries.clear()
        if not (self.enable_trails or self.enable_dashed_lines or self.show_paths):
            return
        trails, links, routes = [], [], []
        squads = {}
        for drone in drones:
            if drone.destroyed:
                continue
            if self.enable_trails and len(drone.trail) > 1:
                trails.append((drone.trail, self._drone_color(drone)))
            if self.enable_dashed_lines and getattr(drone, "_squad_id", None) is not None:
                squads.setdefault(drone._squad_id, []).append(drone)
            if drone.drone_type in self.offensive_types:
                continue
            if self.enable_dashed_lines:
                target = getattr(drone, "_assigned_target", None)
                if target is not None and target.is_alive():
                    echo = getattr(target, "_afterimage", None)
                    end = echo if echo is not None else target.position
                    links.append((drone.position, end, (1., .67, .20) if echo is not None else (.20, .86, 1.)))
            if self.show_paths:
                path = getattr(drone, "_cbs_path", None)
                if path and len(path) >= 2:
                    # A shortcut between decimated points can cross a building.
                    # Preserve planner bends, including the two sides of a roof.
                    routes.append((path, (1., .85, .2)))
                    route_name = drone.name
        wings = [
            ([d.position for d in sorted(members, key=lambda d: d._wing)], (1., .55, .42))
            for members in squads.values() if len(members) > 1
        ]
        material = self.rendering.MaterialRecord()
        material.shader = "unlitLine"
        material.base_color = (1., 1., 1., 1.)
        material.line_width = 1.
        if trails:
            self._safe_add_dynamic_geometry("trail_fleet", batch_paths(trails), material)
        if links:
            self._safe_add_dynamic_geometry("assign_fleet", batch_dashes(links), material)
        if wings:
            self._safe_add_dynamic_geometry("squad_wings", batch_paths(wings), material)
        if routes:
            key = route_name if len(routes) == 1 else "fleet"
            self._safe_add_dynamic_geometry(f"cbspath_{key}", batch_paths(routes), material)

    def _drone_template(self, kind):
        """Open3D copies CPU buffers on upload. Share immutable assets by model type."""
        if kind not in self._drone_templates:
            cfg = (self._config or {}).get("visual") or {}
            assets = cfg.get("drone_assets") or {}
            spans = cfg.get("drone_asset_spans") or {}
            asset = assets.get(kind) if isinstance(assets, dict) else None
            defender = float(cfg.get("defender_model_span", 12.) or 12.)
            default = defender if kind in {"ScoutDrone", "InterceptorDrone"} else cfg.get("drone_asset_span", 6.)
            span = spans.get(kind, default) if isinstance(spans, dict) else default
            color = self._color_for_type(kind)
            try:
                mesh = create_drone_model_mesh(
                    color=color, drone_type=kind, asset_path=asset or cfg.get("drone_asset"),
                    asset_types=None if asset else cfg.get("drone_asset_types"),
                    target_span=float(span), max_triangles=int(cfg.get("drone_asset_max_triangles", 4000)),
                    defender_span=defender,
                )
            except Exception:
                LOGGER.exception("Drone model failed, using procedural fallback")
                mesh = create_drone_model_mesh(color=color)
            material = self.rendering.MaterialRecord()
            # Tint is baked into vertex colors once. Neutral albedo preserves
            # that tint, including neutral components such as motors.
            material.shader = "defaultLit"
            material.base_color = (.57, .57, .57, 1.)
            material.base_roughness = .55
            material.base_metallic = .08
            material.base_reflectance = .3
            self._drone_templates[kind] = mesh, material
        return self._drone_templates[kind]

    def _draw_fleet(self, drones, rebuild, *, restore=False):
        cfg = (self._config or {}).get("visual") or {}
        face = cfg.get("drone_face_velocity", True)
        min_speed = max(0., float(cfg.get("drone_turn_min_speed", .5)))
        offsets = cfg.get("drone_yaw_offsets") or {}
        dt = 1. / self._history.fps
        blend = 1. - math.exp(-max(.1, float(cfg.get("drone_turn_smoothing", 8.))) * dt)
        step = max(.1, float(cfg.get("drone_turn_rate", 6.))) * dt

        live = set()
        transform = np.eye(4)
        for drone in drones:
            if drone.destroyed:
                continue
            name = f"drone_{drone.name}"
            live.add(name)
            if name not in self.drone_geoms:
                self._add_moving_geometry(name, *self._drone_template(drone.drone_type))
            yaw = getattr(drone, "_recorded_yaw", self._drone_yaw.get(name, 0.))
            vx, vy = drone.velocity[:2]
            if face and not restore and self._history.cursor is None and math.hypot(vx, vy) >= min_speed:
                target = math.atan2(vy, vx) + math.radians(float(offsets.get(drone.drone_type, 0.)))
                if name not in self._drone_yaw:
                    yaw = target
                else:
                    diff = math.remainder(target - yaw, math.tau)
                    yaw += max(-step, min(step, diff * blend))
                self._drone_yaw[name] = yaw
            pose = (*drone.position, yaw)
            if self.drone_geoms.get(name) != pose:
                c, s = math.cos(yaw), math.sin(yaw)
                transform[0, 0], transform[0, 1] = c, -s
                transform[1, 0], transform[1, 1] = s, c
                transform[:3, 3] = drone.position
                self.scene.set_geometry_transform(name, transform)
                self.drone_geoms[name] = pose
        for name in self.drone_geoms.keys() - live:
            self.scene.remove_geometry(name)
            del self.drone_geoms[name]
            if self._history.cursor is None:
                self._drone_yaw.pop(name, None)
        if self._observer.name:
            self._follow_view(drones, snap=restore or self._history.cursor is not None)
        if rebuild:
            self._rebuild_lines(drones)

    def update(self, drones: List[BaseDrone], detections, base_health: float, base_position):
        if not self.is_open:
            return
        if not self._window_icon_applied:
            self._apply_window_icon()

        # Commit the completed simulation step before applying pause/seek.
        # The initial static view of a map loaded while paused is frame zero.
        self._last_drones = list(drones)
        self._last_health = base_health
        if not self.paused:
            self._frame_counter += 1
            self._sim_elapsed = self._frame_counter / self._history.fps
        if not self.map_initialized:
            self._init_map_data()
        if not self.static_objects_added:
            self._add_static_objects(base_position)
        self._sync_radar_geoms()
        self._update_base_indicator()
        self._update_radar_indicators()

        if self.minimal_mode:
            self.process_commands()
            return
        rebuild = (self._frame_counter % self.geometry_update_every) == 0

        self._draw_fleet(drones, rebuild)

        self._update_effects(drones, self._sim_elapsed)
        if not self.paused:
            self._history.capture(drones, base_health, elapsed=self._sim_elapsed, radars=self._pending_radars,
                                  effects=self.active_effects.values(), yaw=self._drone_yaw)
        self.process_commands()
        if not self.is_open or self._history.cursor is not None:
            return

        # ===== FPS 跟踪和 HUD 更新 =====
        import time as _time
        now_ = _time.perf_counter()
        if not hasattr(self, '_last_fps_tick'):
            self._last_fps_tick = now_
        dt = now_ - self._last_fps_tick
        self._last_fps_tick = now_
        if dt > 0:
            self._fps_accum_time += dt
            self._fps_frame_count += 1
            if self._fps_accum_time >= 0.5:
                self._fps_current = self._fps_frame_count / self._fps_accum_time
                self._fps_frame_count = 0
                self._fps_accum_time = 0.0

        self._ui.sample(drones, base_health, force=self._frame_counter == 1 or self.paused)

        self.scene_widget.force_redraw()
        self.window.post_redraw()

    def close_window(self):
        """Finish the single GUI session, even if the OS already closed the window."""
        if self.window is None:
            return
        # quit() removes windows without invoking their close callbacks.
        if self.scene_widget is not None:
            self._on_close()
        self.window = None
        self.app.quit()
        _release_filament(self.app, self.o3d)
