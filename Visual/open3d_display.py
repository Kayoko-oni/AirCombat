from typing import List
import copy
import ctypes
import logging
import numpy as np

import yaml
import os
import subprocess
from pathlib import Path
from utils.obj_voxelizer import voxelize_obj
from utils.map_grid import MapGrid

from utils.map_loader import generate_buildings
from drones.base_drone import BaseDrone
from Visual.render_utils import (
    create_drone_mesh,
    create_path_line,
    create_drone_model_mesh,
    create_guts_base_mesh,
    create_dashed_line,
    load_explosion_frames,
)


LOGGER = logging.getLogger(__name__)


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
        try:   # S7f：HUD 绝对定位导致顶层子控件多，这条 WARNING 无害，静音到 Error 级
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
        self.window = self.app.create_window("AirCombat", 1024, 768)
        self.scene_widget = self.gui.SceneWidget()
        self.scene_widget.scene = self.rendering.Open3DScene(self.window.renderer)
        self.scene = self.scene_widget.scene   # S8a：别名，光照/阴影/天空从这里设置
        self.window.add_child(self.scene_widget)
        try:   # S8a：柔和阴影 + 暖色太阳 + 天空底色（不改几何）
            sun_dir = np.array([-0.35, -0.5, -0.8], dtype=np.float32)
            sun_color = np.array([1.0, 0.96, 0.90], dtype=np.float32)
            bg_color = np.array([0.62, 0.72, 0.86, 1.0], dtype=np.float32)
            self.scene.set_lighting(self.scene.SOFT_SHADOWS, sun_dir)
            self.scene.scene.enable_sun_light(True)
            # 注意：本机 Open3D 的签名是 (direction, color, intensity)
            self.scene.scene.set_sun_light(sun_dir, sun_color, 60000.0)
            self.scene.set_background(bg_color)
            self.scene.show_skybox(False)
        except Exception as exc:
            LOGGER.warning("[Visual] lighting setup failed: %s", exc)

        self.drone_geoms = {}          # 存活无人机几何体名称 -> True
        self._drone_yaw = {}           # 无人机几何体当前朝向（弧度）
        self._last_turn_tick = None    # 朝向平滑用的上一帧时间
        self._base_indicator_info = None  # 基地指示箭头的基准位置/浮动参数
        self._radar_indicator_info = {}   # 雷达绿色箭头的基准位置/浮动参数
        self.active_effects = {}       # 特效信息: key -> dict
        self._effect_handled = set()   # 已经创建过特效的无人机名称（避免重复创建）
        self._explosion_frames_loaded = False
        self._explosion_frames = None
        self._explosion_texture = None

        # ── 美化 HUD：多标签堆叠面板（纯 ASCII，无 Unicode 方框）──
        # 颜色常量
        self._hud_bg   = self.gui.Color(0.03, 0.03, 0.08, 0.80)  # 深色面板背景
        self._hud_white   = self.gui.Color(0.95, 0.95, 0.97, 1.0)  # 主文字
        self._hud_dim     = self.gui.Color(0.50, 0.50, 0.55, 1.0)  # 弱化文字
        self._hud_green   = self.gui.Color(0.15, 0.90, 0.25, 1.0)  # 血量高
        self._hud_orange  = self.gui.Color(1.00, 0.65, 0.10, 1.0)  # 血量中 / EW 警告
        self._hud_red     = self.gui.Color(0.95, 0.20, 0.20, 1.0)  # 血量低 / 危险
        self._hud_purple  = self.gui.Color(0.65, 0.20, 0.85, 1.0)  # Attack
        self._hud_yellow  = self.gui.Color(1.00, 0.85, 0.10, 1.0)  # Tank
        self._hud_blue    = self.gui.Color(0.15, 0.60, 1.00, 1.0)  # EW
        self._hud_darkred = self.gui.Color(0.90, 0.10, 0.25, 1.0)  # ARD
        self._hud_emerald = self.gui.Color(0.15, 0.80, 0.20, 1.0)  # Scout
        self._hud_cyan    = self.gui.Color(0.15, 0.80, 0.95, 1.0)  # Interceptor
        self._hud_brown   = self.gui.Color(1.00, 0.40, 0.10, 1.0)

        # HUD 布局常量
        self._hud_x = 16
        self._hud_y0 = 12
        self._hud_w = 440
        self._hud_row_h = 22
        self._hud_gap = 10

        # 所有 HUD 标签行
        self._hud_labels = {}
        self._hud_rows = {
            "title":    0,
            "offense":  2,
            "defense":  3,
            "status":   5,
            "radar":    6,
            "hp":       7,
            "legend_off": 9,
            "legend_def": 10,
            "controls": 12,
        }
        for key in self._hud_rows:
            lbl = self.gui.Label("")
            lbl.background_color = self._hud_bg
            self.window.add_child(lbl)
            self._hud_labels[key] = lbl

        # S7c：底部命令栏（TextEdit + Run + 反馈行）
        self._cmd_queue = []
        self._cmd_buffer = ""
        self._cmd_edit = None
        self._cmd_run = None
        self._cmd_paste = None
        self._cmd_feedback = None
        self._cmd_buttons = []
        self._last_drones = []
        try:
            self._cmd_edit = self.gui.TextEdit()
            self._cmd_edit.placeholder_text = "cmd: help"
            self._cmd_edit.set_on_value_changed(self._on_cmd_value_changed)
            self.window.add_child(self._cmd_edit)

            self._cmd_run = self.gui.Button("Run")
            self._cmd_run.set_on_clicked(self._submit_cmd)
            self.window.add_child(self._cmd_run)

            self._cmd_paste = self.gui.Button("Paste")
            self._cmd_paste.set_on_clicked(self._paste_into_edit)
            self.window.add_child(self._cmd_paste)

            self._cmd_feedback = self.gui.Label("cmd: help")
            self.window.add_child(self._cmd_feedback)

            # S7d：快捷按钮行（点击即入队，走同一套 _execute_cmd）
            for _label, _cmd in (("Paths", "paths"), ("Trails", "trails"),
                                 ("Pause", "pause"), ("Resume", "resume"),
                                 ("Stats", "stats"), ("Quit", "quit")):
                _btn = self.gui.Button(_label)
                _btn.set_on_clicked(lambda c=_cmd: self._cmd_queue.append(c))
                self.window.add_child(_btn)
                self._cmd_buttons.append(_btn)
        except Exception as exc:
            print(f"[Cmd] command bar unavailable: {exc}")

        # FPS 追踪
        self._fps_frame_count = 0
        self._fps_accum_time = 0.0
        self._fps_current = 0.0
        self._sim_elapsed = 0.0

        # Set scene widget to fill the window
        self.scene_widget.frame = self.gui.Rect(0, 0, self.window.content_rect.width, self.window.content_rect.height)

        self.is_open = True
        self.paused = False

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
        self.drone_color_names = {
            "AttackDrone": "purple",
            "TankDrone": "yellow",
            "AntiRadiationDrone": "deep-red",
            "ScoutDrone": "green",
            "InterceptorDrone": "cyan",
        }

        # Set up camera
        bounds = self.o3d.geometry.AxisAlignedBoundingBox(
            np.array([-1000, -1000, -100], dtype=np.float64),
            np.array([1000, 1000, 100], dtype=np.float64),
        )
        center = np.array([0.0, 0.0, 0.0], dtype=np.float32)
        self.scene_widget.setup_camera(45.0, bounds, center)
        self.scene_widget.set_view_controls(self.gui.SceneWidget.Controls.ROTATE_CAMERA)

    def _mouse_callback(self, event):
        if event.type == self.gui.MouseEvent.Type.BUTTON_DOWN:
            try:
                self.window.set_focus_widget(self.scene_widget)   # S7b-E：按键优先进窗口
            except Exception:
                pass
        if event.type == self.gui.MouseEvent.Type.BUTTON_DOWN and event.is_button_down(self.gui.MouseButton.RIGHT):
            bounds = self.o3d.geometry.AxisAlignedBoundingBox(
                np.array([-1000, -1000, -100], dtype=np.float64),
                np.array([1000, 1000, 100], dtype=np.float64),
            )
            center = np.array([0.0, 0.0, 0.0], dtype=np.float32)
            self.scene_widget.setup_camera(45.0, bounds, center)
            return self.gui.SceneWidget.EventCallbackResult.CONSUMED
        return self.gui.SceneWidget.EventCallbackResult.IGNORED

    def _key_callback(self, event):
        """键盘快捷键：R=重置视角 P=暂停 T=切换路径显示"""
        if event.type == self.gui.KeyEvent.Type.DOWN:
            if getattr(event, "is_repeat", False):   # 按住不放时不重复切换（S7b-E）
                return self.gui.SceneWidget.EventCallbackResult.CONSUMED
            key = event.key
            if key == 256:   # Esc：把焦点还给 3D 场景
                try:
                    self.window.set_focus_widget(self.scene_widget)
                except Exception:
                    pass
                return self.gui.SceneWidget.EventCallbackResult.CONSUMED
            if key == ord('R') or key == ord('r'):
                bounds = self.o3d.geometry.AxisAlignedBoundingBox(
                    np.array([-1000, -1000, -100], dtype=np.float64),
                    np.array([1000, 1000, 100], dtype=np.float64),
                )
                center = np.array([0.0, 0.0, 0.0], dtype=np.float32)
                self.scene_widget.setup_camera(45.0, bounds, center)
                return self.gui.SceneWidget.EventCallbackResult.CONSUMED
            elif key == ord('P') or key == ord('p'):
                self.paused = not self.paused
                print(f"[HUD] Paused: {self.paused}")
                return self.gui.SceneWidget.EventCallbackResult.CONSUMED
            elif key == ord('T') or key == ord('t'):
                self._toggle_paths()
                return self.gui.SceneWidget.EventCallbackResult.CONSUMED
        return self.gui.SceneWidget.EventCallbackResult.IGNORED

    def _paste_into_edit(self) -> None:
        """按钮粘贴：读剪贴板 → 清洗 → 写入输入框 → 立即提交执行（S7f）。"""
        text = (self._read_clipboard() or "").replace("\n", " ").replace("\r", " ").strip()
        if not text:
            if self._cmd_feedback is not None:
                self._cmd_feedback.text = "clipboard unavailable"
            return
        if self._cmd_edit is not None:
            self._cmd_edit.text_value = text
        self._submit_cmd()          # 粘贴即执行，不用再按回车
        if self._cmd_feedback is not None:
            self._cmd_feedback.text = f"> {text[:80]}"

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

    def _on_window_key(self, event) -> bool:
        """窗口级键盘：Enter 提交、Ctrl+V 粘贴；其余不拦截。"""
        try:
            if event.type != self.gui.KeyEvent.Type.DOWN:
                return False
            key = getattr(event, "key", 0)
            ctrl = False
            try:
                ctrl = bool(self.window.get_key_modifiers() & self.gui.KeyModifier.CTRL)
            except Exception:
                ctrl = False
            if key in (13, 10):                       # Enter
                if (self._cmd_buffer or "").strip():
                    self._submit_cmd()
                return True
            if ctrl and key in (ord('V'), ord('v')):
                text = self._read_clipboard()
                if not text:
                    if self._cmd_feedback is not None:
                        self._cmd_feedback.text = "clipboard unavailable"
                    return True
                text = text.replace("\n", " ").replace("\r", " ").strip()
                if self._cmd_edit is not None:
                    self._cmd_edit.text_value = text
                if self._cmd_feedback is not None:
                    self._cmd_feedback.text = f"pasted: {text[:60]}"
                return True
        except Exception as exc:
            if self._cmd_feedback is not None:
                self._cmd_feedback.text = f"key error: {exc}"
        return False

    def open_window(self):
        try:   # S8b-4j：只环绕、不滚转（保持上方向）
            self.scene_widget.set_view_controls(
                self.gui.SceneWidget.Controls.ROTATE_CAMERA_SPHERE)
        except Exception as exc:
            print(f"[Visual] camera controls not applied: {exc}")
        self.scene_widget.set_on_mouse(self._mouse_callback)
        self.scene_widget.set_on_key(self._key_callback)
        self.window.set_on_key(self._on_window_key)
        self.window.set_on_layout(self._on_layout)
        # Set the native icon before the taskbar button is created; doing it
        # after show() leaves the taskbar button on Python's default icon.
        self._apply_window_icon()
        self.window.show(True)
        self._apply_window_icon()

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
        from Visual.render_utils import create_guts_base_mesh, load_base_asset_mesh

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
        self.scene_widget.scene.add_geometry("base_indicator", mesh, material)
        self._base_indicator_info = {
            "base": [float(base_position[0]), float(base_position[1]), float(base_position[2])],
            "height": gap,
            "bob": bool(_vis.get("base_indicator_bob", True)),
            "amplitude": max(0.0, float(_vis.get("base_indicator_bob_amplitude", 2.5) or 2.5)),
            "period": max(0.25, float(_vis.get("base_indicator_bob_period", 2.0) or 2.0)),
        }
        self._update_base_indicator()

    def _update_base_indicator(self):
        """让基地箭头围绕基准高度做上下浮动。"""
        info = getattr(self, "_base_indicator_info", None)
        if info is None:
            return
        offset = 0.0
        if info["bob"]:
            t = float(self._sim_elapsed)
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
            LOGGER.warning("explosion frames loaded: %d from %s (texture=%s)",
                           len(self._explosion_frames or []), asset,
                           self._explosion_texture is not None)
        except Exception:
            LOGGER.exception("explosion frame asset failed; explosion effect disabled")
            self._explosion_frames = None
            self._explosion_texture = None
        return self._explosion_frames

    def _remove_effect_geometry(self, effect_key, info):
        names = info.get("keys") or [effect_key]
        for gname in names:
            try:
                self.scene_widget.scene.remove_geometry(gname)
            except Exception:
                pass
        self.active_effects.pop(effect_key, None)

    def _set_frame_explosion(self, effect_key, info, elapsed):
        """按固定层级间隔缩放 timeframe explosion 的静态层。"""
        interval = float(info.get("interval", 0.25))
        start = info["start_pos"]
        for fi, gname in enumerate(info.get("keys", [])):
            t = elapsed - fi * interval
            if fi == 0:
                scale = 1.0
            elif t <= 0.0:
                scale = 0.0
            else:
                scale = min(1.0, t / interval)
            mat = np.eye(4, dtype=np.float64)
            mat[0, 0] = mat[1, 1] = mat[2, 2] = scale
            mat[:3, 3] = start
            try:
                self.scene_widget.scene.set_geometry_transform(gname, mat)
            except Exception:
                pass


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
        """首帧把已登记的雷达逐座加入场景（S9b-3：便于被摧毁时单独移除）。"""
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
            self._radar_by_name = {str(r.name): r for r in radars}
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
                    self.scene_widget.scene.add_geometry(aname, arrow, arrow_material)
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
        t = float(self._sim_elapsed)
        for rname, info in list(info_map.items()):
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

    def _sync_radar_geoms(self):
        """S9b-3：雷达被摧毁后移除对应锥体（HUD 计数不动）。"""
        names = getattr(self, "_radar_cone_names", None)
        if not names:
            return
        for rname, gname in list(names.items()):
            radar = getattr(self, "_radar_by_name", {}).get(rname)
            if radar is None or not radar.is_alive():
                try:
                    self.scene_widget.scene.remove_geometry(gname)
                except Exception:
                    pass
                try:
                    self.scene_widget.scene.remove_geometry(f"radar_arrow_{rname}")
                except Exception:
                    pass
                getattr(self, "_radar_indicator_info", {}).pop(rname, None)
                names.pop(rname, None)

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
        r = self.window.content_rect
        self.scene_widget.frame = self.gui.Rect(0, 0, r.width, r.height)
        bar_w = int(r.width * 0.42)
        if getattr(self, "_cmd_edit", None) is not None:
            self._cmd_edit.frame = self.gui.Rect(r.x + 16, r.y + r.height - 40, bar_w, 28)
        if getattr(self, "_cmd_run", None) is not None:
            self._cmd_run.frame = self.gui.Rect(r.x + 24 + bar_w, r.y + r.height - 40, 64, 28)
        if getattr(self, "_cmd_paste", None) is not None:
            self._cmd_paste.frame = self.gui.Rect(r.x + 92 + bar_w, r.y + r.height - 40, 64, 28)
        if getattr(self, "_cmd_buttons", None):
            _bx = r.x + 16
            for _btn in self._cmd_buttons:
                _btn.frame = self.gui.Rect(_bx, r.y + r.height - 76, 80, 28)
                _bx += 86
        if getattr(self, "_cmd_feedback", None) is not None:
            self._cmd_feedback.frame = self.gui.Rect(r.x + 16, r.y + r.height - 104, r.width - 32, 24)
        return self.gui.Widget.EventCallbackResult.HANDLED

    def process_commands(self) -> None:
        """消费命令队列（update 帧边界 / pause 分支共用）。"""
        while self._cmd_queue:
            self._execute_cmd(self._cmd_queue.pop(0))
        try:
            self.window.post_redraw()      # S7d：暂停时也能看到反馈/按钮状态
        except Exception:
            pass

    def _on_cmd_value_changed(self, text: str) -> None:
        """TextEdit 完成编辑（回车）即提交；普通输入不入队。"""
        self._cmd_buffer = text
        if text.strip():
            self._submit_cmd()

    def _submit_cmd(self) -> None:
        """优先读输入框当前文本；空文本直接返回（幂等，配合 ENTER 不会双提交）。"""
        raw = ""
        try:
            if self._cmd_edit is not None:
                raw = self._cmd_edit.text_value or ""
        except Exception:
            pass
        cmd = raw.strip() or (self._cmd_buffer or "").strip()
        self._cmd_buffer = ""
        try:
            if self._cmd_edit is not None:
                self._cmd_edit.text_value = ""
        except Exception:
            pass
        if cmd:
            self._cmd_queue.append(cmd)

    def _execute_cmd(self, cmd: str) -> None:
        """在帧边界执行一条命令；未知/异常只回显，不抛。"""
        parts = cmd.split()
        head = parts[0].lower()
        arg = parts[1].lower() if len(parts) > 1 else None
        try:
            if head == "help":
                msg = "cmd: help | paths [on|off] | trails [on|off] | dashed [on|off] | pause | resume | reset | stats | quit"
            elif head == "paths":
                self.show_paths = (not self.show_paths) if arg is None else (arg == "on")
                msg = f"paths {'on' if self.show_paths else 'off'}"
            elif head == "trails":
                self.enable_trails = (not self.enable_trails) if arg is None else (arg == "on")
                msg = f"trails {'on' if self.enable_trails else 'off'}"
            elif head == "dashed":
                self.enable_dashed_lines = (not self.enable_dashed_lines) if arg is None else (arg == "on")
                msg = f"dashed {'on' if self.enable_dashed_lines else 'off'}"
            elif head == "pause":
                self.paused = True
                msg = "paused (time frozen)"
            elif head == "resume":
                self.paused = False
                msg = "running"
            elif head == "reset":
                self._reset_camera()
                msg = "camera reset"
            elif head == "stats":
                paths = sum(1 for d in self._last_drones if getattr(d, "_cbs_path", None))
                msg = (f"FPS={self._fps_current:.1f} frame={self._frame_counter} "
                       f"drones={len(self._last_drones)} paths={paths} paused={self.paused}")
                print(f"[Stats] {msg}")
            elif head == "quit":
                self.paused = False
                self.is_open = False
                self.window.close()
                return
            else:
                msg = f"unknown: {head}"
        except Exception as exc:      # 任何命令异常都只回显
            msg = f"error: {exc}"
        if self._cmd_feedback is not None:
            self._cmd_feedback.text = msg

    def _reset_camera(self) -> None:
        bounds = self.o3d.geometry.AxisAlignedBoundingBox(
            np.array([-1000, -1000, -100], dtype=np.float64),
            np.array([1000, 1000, 100], dtype=np.float64),
        )
        center = np.array([0.0, 0.0, 0.0], dtype=np.float32)
        self.scene_widget.setup_camera(45.0, bounds, center)

    def _toggle_paths(self) -> None:
        """按钮/快捷键共用的路径开关（S7b-E：焦点不可靠时用按钮）。"""
        self.show_paths = not self.show_paths
        print(f"[HUD] Show paths: {self.show_paths}")

    def _color_for_type(self, drone_type: str):
        return self.drone_color_map.get(drone_type, (0.7, 0.7, 0.7))

    def _drone_color(self, drone: BaseDrone):
        return self._color_for_type(drone.drone_type)

    def _label_text(self, drone: BaseDrone, nearest_dist: float):
        return f"{drone.name} ({drone.drone_type})\nD={nearest_dist:.1f}"

    def _nearest_enemy_distance(self, drone: BaseDrone, others: List[BaseDrone]) -> float:
        best = float("inf")
        for other in others:
            if other is drone or not other.is_alive():
                continue
            dist = sum((p - q) ** 2 for p, q in zip(drone.position, other.position)) ** 0.5
            if dist < best:
                best = dist
        return best if best != float("inf") else 0.0

    # ── 美化版 HUD：多标签行，纯 ASCII ──

    @staticmethod
    def _bar_ascii(pct: float, width: int = 16) -> str:
        """ASCII 进度条：使用 # 和 - 字符，例如 [############----]"""
        pct = max(0.0, min(100.0, pct))
        filled = max(0, min(width, int(round(pct / 100.0 * width))))
        return "[" + "#" * filled + "-" * (width - filled) + "]"

    def _refresh_hud(self, drones: list, base_health: float) -> None:
        """每帧刷新所有 HUD 行标签的文本与颜色。"""
        active = [d for d in drones if not d.destroyed]
        tc = {t: sum(1 for d in active if d.drone_type == t) for t in self.drone_color_map}

        # FPS + 时间
        fps_str = f"{self._fps_current:5.1f}"
        mins = int(self._sim_elapsed // 60)
        secs = int(self._sim_elapsed % 60)
        time_str = f"{mins:02d}:{secs:02d}"

        # ── 设置每行文字与颜色 ──
        labels = self._hud_labels

        # 标题行
        labels["title"].text = "===  AIR  COMBAT  SIMULATION  ==="
        labels["title"].text_color = self._hud_white

        # 进攻方行
        off_parts = f"Attack: {tc['AttackDrone']}    Tank: {tc['TankDrone']}    ARD: {tc['AntiRadiationDrone']}"
        labels["offense"].text = off_parts
        labels["offense"].text_color = self._hud_orange

        # 防守方行
        def_parts = f"Scout: {tc['ScoutDrone']}    Inter: {tc['InterceptorDrone']}"
        labels["defense"].text = def_parts
        labels["defense"].text_color = self._hud_cyan

        # 状态行
        status_text = f"Offense: {sum(tc[t] for t in ['AttackDrone','TankDrone','AntiRadiationDrone'])}    Defense: {sum(tc[t] for t in ['ScoutDrone','InterceptorDrone'])}"
        labels["status"].text = status_text
        labels["status"].text_color = self._hud_dim

        # 雷达行（render=false 也显示）
        _radars = getattr(self, "_pending_radars", []) or []
        _alive = sum(1 for r in _radars if getattr(r, "is_alive", lambda: False)())
        labels["radar"].text = f"Radar: {_alive}/{len(_radars)}"
        labels["radar"].text_color = self._hud_red if _alive == 0 else self._hud_brown

        # 血量条行
        bar = self._bar_ascii(base_health)
        hp_text = f"Base HP  {bar}  {base_health:5.1f}%"
        labels["hp"].text = hp_text
        if base_health > 60:
            labels["hp"].text_color = self._hud_green
        elif base_health > 30:
            labels["hp"].text_color = self._hud_orange
        else:
            labels["hp"].text_color = self._hud_red

        # 图例行（已移除 EW/AEW 机型）
        labels["legend_off"].text = "* Attack = purple    Tank = yellow    ARD = red"
        labels["legend_off"].text_color = self._hud_dim
        labels["legend_def"].text = "+ Scout = green    Inter = cyan"
        labels["legend_def"].text_color = self._hud_dim

        # 控制行
        ctrl_text = f"FPS: {fps_str}    Time: {time_str}    [R] Reset    [P] Pause    [T] Paths"
        labels["controls"].text = ctrl_text
        labels["controls"].text_color = self._hud_dim

        # ── 更新每行的 frame 位置 ──
        row_h = self._hud_row_h
        w = self._hud_w
        x = self._hud_x
        for key, row_idx in self._hud_rows.items():
            y = self._hud_y0 + row_idx * (row_h + self._hud_gap)
            self._hud_labels[key].frame = self.gui.Rect(x, y, w, row_h)

    # 保留旧名兼容
    def _status_text(self, drones, base_health):
        return " "  # 不再使用单一大标签

    def _safe_add_dynamic_geometry(self, name: str, geometry, material) -> bool:
        """Add dynamic geometry defensively to avoid GUI crashes from invalid shapes."""
        if geometry is None:
            return False
        # 同名几何体重复添加时 Open3D 只打 WARNING 但不抛异常，
        # 会让 dynamic_geometries 与实际场景图不一致，这里显式拦截。
        if self.scene_widget.scene.has_geometry(name):
            return False
        try:
            self.scene_widget.scene.add_geometry(name, geometry, material)
            self.dynamic_geometries.add(name)
            return True
        except Exception as exc:
            print(f"[WARN] Skip geometry {name}: {exc}")
            return False

    def update(self, drones: List[BaseDrone], detections, base_health: float, base_position):
        if not self.is_open:
            return
        if not self._window_icon_applied:
            self._apply_window_icon()

        # S7c/S7d：帧边界统一消费命令（pause 时由 main 直接调 process_commands）
        self._last_drones = list(drones)
        self.process_commands()
        if not self.is_open:      # quit 命令已关窗
            return

        if not self.map_initialized:
            self._init_map_data()
        if not self.static_objects_added:
            self._add_static_objects(base_position)
        self._sync_radar_geoms()   # S9b-3：被摧毁的雷达锥体移除
        self._update_base_indicator()
        self._update_radar_indicators()

        self._frame_counter += 1
        if self.minimal_mode:      # D2：只刷场景，不更新任何几何/HUD
            return
        rebuild = (self._frame_counter % self.geometry_update_every) == 0

        # 清理每帧重建的动态几何体（轨迹、虚线等）——D1：只在重建帧清理，避免闪烁
        if rebuild:
            for name in list(self.dynamic_geometries):
                try:
                    self.scene_widget.scene.remove_geometry(name)
                except Exception:
                    pass
            self.dynamic_geometries.clear()

        offensive = [d for d in drones if d.drone_type in self.offensive_types and not d.destroyed]
        defensive = [d for d in drones if d.drone_type not in self.offensive_types and not d.destroyed]

        # S10: optional GLB drone model (per-type opt-in)
        _vis_cfg = (self._config or {}).get("visual") or {}
        _drone_assets = _vis_cfg.get("drone_assets") or {}
        if not isinstance(_drone_assets, dict):
            _drone_assets = {}
        _drone_asset = _vis_cfg.get("drone_asset")
        _drone_types = _vis_cfg.get("drone_asset_types")
        _drone_span = float(_vis_cfg.get("drone_asset_span", 6.0) or 6.0)
        _defender_span = float(_vis_cfg.get("defender_model_span", 12.0) or 12.0)
        _drone_spans = _vis_cfg.get("drone_asset_spans") or {}
        if not isinstance(_drone_spans, dict):
            _drone_spans = {}
        _drone_max_triangles = int(_vis_cfg.get("drone_asset_max_triangles", 4000) or 4000)
        _face_velocity = bool(_vis_cfg.get("drone_face_velocity", True))
        _turn_rate = max(0.1, float(_vis_cfg.get("drone_turn_rate", 6.0) or 6.0))
        _turn_smoothing = max(0.1, float(_vis_cfg.get("drone_turn_smoothing", 8.0) or 8.0))
        _turn_min_speed = max(0.0, float(_vis_cfg.get("drone_turn_min_speed", 0.5) or 0.5))
        _yaw_offsets = _vis_cfg.get("drone_yaw_offsets") or {}
        if not isinstance(_yaw_offsets, dict):
            _yaw_offsets = {}

        import time as _time
        _now_turn = _time.perf_counter()
        if self._last_turn_tick is None:
            _turn_dt = 1.0 / 30.0
        else:
            _turn_dt = min(0.25, max(1e-4, _now_turn - self._last_turn_tick))
        self._last_turn_tick = _now_turn

        # 记录当前存活无人机的名称，用于清理无人机几何体
        current_drone_names = set()

        # ===== 1. 处理存活无人机的模型移动和动态几何体 =====
        for drone in drones:
            if drone.destroyed:
                # 无人机被摧毁：清除其无人机几何体（如果还在）
                name = f"drone_{drone.name}"
                if name in self.drone_geoms:
                    self.scene_widget.scene.remove_geometry(name)
                    del self.drone_geoms[name]
                self._drone_yaw.pop(name, None)
                continue

            # 存活无人机
            name = f"drone_{drone.name}"
            current_drone_names.add(name)
            color = self._drone_color(drone)

            # 无人机模型（矩阵移动）
            if name not in self.drone_geoms:
                _type_asset = _drone_assets.get(drone.drone_type)
                _is_defender = drone.drone_type in {"ScoutDrone", "InterceptorDrone"}
                _type_span = float(_drone_spans.get(
                    drone.drone_type,
                    _defender_span if _is_defender else _drone_span,
                ))
                try:
                    mesh = create_drone_model_mesh(
                        color=color,
                        drone_type=drone.drone_type,
                        asset_path=_type_asset or _drone_asset,
                        asset_types=None if _type_asset else _drone_types,
                        target_span=_type_span,
                        max_triangles=_drone_max_triangles,
                        defender_span=_defender_span,
                    )  # 中心在原点；无资产时回退程序化模型
                except Exception:
                    LOGGER.exception("drone visual model failed; using procedural fallback")
                    mesh = create_drone_model_mesh(color=color)
                material = self.rendering.MaterialRecord()
                material.base_color = color + (1.0,)
                self.scene_widget.scene.add_geometry(name, mesh, material)
                self.drone_geoms[name] = True
            yaw = self._drone_yaw.get(name, 0.0)
            if _face_velocity:
                try:
                    vx = float(drone.velocity[0])
                    vy = float(drone.velocity[1])
                except Exception:
                    vx = vy = 0.0
                speed_xy = float(np.hypot(vx, vy))
                if speed_xy >= _turn_min_speed:
                    target_yaw = float(np.arctan2(vy, vx))
                    target_yaw += np.deg2rad(float(_yaw_offsets.get(drone.drone_type, 0.0)))
                    if name not in self._drone_yaw:
                        yaw = target_yaw
                    else:
                        # shortest-angle interpolation, with both a smoothing
                        # time constant and a hard angular-rate limit
                        diff = (target_yaw - yaw + np.pi) % (2.0 * np.pi) - np.pi
                        blend = 1.0 - np.exp(-_turn_smoothing * _turn_dt)
                        max_step = _turn_rate * _turn_dt
                        step = max(-max_step, min(max_step, diff * blend))
                        yaw = yaw + step
                    self._drone_yaw[name] = yaw
            mat = np.eye(4, dtype=np.float64)
            c, s = np.cos(yaw), np.sin(yaw)
            mat[:3, :3] = np.array([[c, -s, 0.0],
                                    [s,  c, 0.0],
                                    [0.0, 0.0, 1.0]], dtype=np.float64)
            mat[:3, 3] = drone.position[:3]
            self.scene_widget.scene.set_geometry_transform(name, mat)

            # 轨迹线（D1：每 geometry_update_every 帧重建一次）
            if rebuild and self.enable_trails and len(drone.trail) > 1:
                trail_name = f"trail_{drone.name}"
                # 先移除旧的几何体（忽略异常）
                try:
                    self.scene_widget.scene.remove_geometry(trail_name)
                except Exception:
                    pass
                trail_color = self._color_for_type(drone.drone_type)
                path = create_path_line(drone.trail, color=trail_color)
                if path is not None:
                    material_trail = self.rendering.MaterialRecord()
                    material_trail.shader = 'unlitLine'
                    material_trail.base_color = trail_color + (1.0,)
                    self._safe_add_dynamic_geometry(trail_name, path, material_trail)

            # 虚线连线（仅防守方；D1 同上）
            if rebuild and self.enable_dashed_lines and drone in defensive:
                target = getattr(drone, "_assigned_target", None)
                if target is not None and hasattr(target, "position") and target.is_alive():
                    dash = create_dashed_line(drone.position, target.position, color=(1.0, 0.8, 0.0))
                    if dash is not None:
                        material_assign = self.rendering.MaterialRecord()
                        material_assign.shader = 'unlitLine'
                        material_assign.base_color = (1.0, 0.8, 0.0, 1.0)
                        self._safe_add_dynamic_geometry(f"assign_{drone.name}", dash, material_assign)

            # 可选：计算最近敌人距离（用于 HUD）
            enemies = defensive if drone in offensive else offensive
            self._nearest_enemy_distance(drone, enemies)

        # S7a：CBS 规划路径（T 键开关；只在 rebuild 帧画）
        if rebuild and self.show_paths:
            for d in defensive:
                path = getattr(d, "_cbs_path", None)
                if not path or len(path) < 2:
                    continue
                if len(path) > 80:
                    step = max(1, (len(path) + 79) // 80)   # 抽稀到 <=80 点
                    path = path[::step]
                line = create_path_line(path, color=(1.0, 0.85, 0.2))
                if line is not None:
                    mat = self.rendering.MaterialRecord()
                    mat.shader = "unlitLine"
                    mat.base_color = (1.0, 0.85, 0.2, 1.0)
                    self._safe_add_dynamic_geometry(f"cbspath_{d.name}", line, mat)

        # ===== 2. 清理不再存活的无人机几何体 =====
        for geom_name in list(self.drone_geoms.keys()):
            if geom_name not in current_drone_names:
                self.scene_widget.scene.remove_geometry(geom_name)
                del self.drone_geoms[geom_name]
                self._drone_yaw.pop(geom_name, None)

        # ===== 3. 处理持久化的坠毁/爆炸特效 =====
        import time
        now = time.time()

        # 第一步：无人机被摧毁的当帧立刻生成爆炸，不再等待 falling/impact
        for drone in drones:
            if not drone.destroyed:
                continue
            effect_key = f"effect_{drone.name}"
            if effect_key in self.active_effects or drone.name in self._effect_handled:
                continue
            _vis = (self._config or {}).get("visual") or {}
            start_pos = np.array([
                float(drone.position[0]),
                float(drone.position[1]),
                max(float(drone.position[2]),
                    float(_vis.get("ground_z", 0.0) or 0.0) + 0.5),
            ], dtype=np.float64)
            frames = self._get_explosion_frames()
            if not frames:
                LOGGER.error("[Explosion] no frames available; effect skipped")
                self._effect_handled.add(drone.name)
                continue
            interval = max(0.02, float(
                _vis.get("explosion_frame_interval", 0.25) or 0.25))
            frame_color = tuple(_vis.get(
                "explosion_color", (1.0, 0.35, 0.08)
            ))
            material = self.rendering.MaterialRecord()
            material.shader = "defaultUnlit"
            if self._explosion_texture is not None:
                # 原贴图 + 原 UV；不染色、不覆盖 base_color。
                material.albedo_img = self._explosion_texture
            else:
                material.base_color = tuple(frame_color[:3]) + (1.0,)
            keys = []
            for fi, frame_mesh in enumerate(frames):
                key = f"{effect_key}_f{fi}"
                mesh_copy = copy.deepcopy(frame_mesh)
                self.scene_widget.scene.add_geometry(key, mesh_copy, material)
                keys.append(key)
            info = {
                "type": "explosion_frames",
                "start_time": now,
                "duration": max(0.2, float(_vis.get(
                    "explosion_duration", interval * len(frames)
                ) or (interval * len(frames)))),
                "start_pos": start_pos,
                "keys": keys,
                "interval": interval,
                "frames": frames,
            }
            self.active_effects[effect_key] = info
            self._set_frame_explosion(effect_key, info, 0.0)
            self._effect_handled.add(drone.name)

        # 第二步：更新所有已存在的特效
        for effect_key, info in list(self.active_effects.items()):
            elapsed = now - info['start_time']
            if info['type'] == 'explosion_frames':
                if elapsed >= info['duration']:
                    self._remove_effect_geometry(effect_key, info)
                    continue
                self._set_frame_explosion(effect_key, info, elapsed)

        # 第三步：清理已经完全移除的无人机的特效记录
        existing_drone_names = {d.name for d in drones}
        for name in list(self._effect_handled):
            if name not in existing_drone_names:
                self._effect_handled.discard(name)
        for effect_key in list(self.active_effects.keys()):
            drone_name = effect_key[7:]  # 去掉 "effect_"
            if drone_name not in existing_drone_names:
                info = self.active_effects.get(effect_key, {})
                # 爆炸可以比机体存活时间更长；让它自己按 duration 清理。
                if info.get("type") == "explosion_frames":
                    continue
                self._remove_effect_geometry(effect_key, info)
                self._effect_handled.discard(drone_name)

        # ===== 4. FPS 跟踪和 HUD 更新 =====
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

        if self._fps_current > 0:
            self._sim_elapsed += 1.0 / self._fps_current
        else:
            self._sim_elapsed += 0.016
        self._refresh_hud(drones, base_health)

        self.scene_widget.force_redraw()
        self.window.post_redraw()

    def close_window(self):
        if not self.is_open:
            return
        try:
            self.window.close()
        finally:
            self.is_open = False
        try:
            # Ensure the GUI thread shuts down before interpreter finalizes.
            self.app.quit()
        except Exception:
            pass

    @staticmethod
    def _dashed_line_points(start, end, dash_length=8.0, gap_length=6.0):
        start = np.array(start)
        end = np.array(end)
        vec = end - start
        dist = np.linalg.norm(vec)
        if dist < 1e-6:
            return None
        dirv = vec / dist
        segment = dash_length + gap_length
        count = int(dist // segment)
        points = []
        for i in range(count):
            s = start + dirv * (i * segment)
            e = start + dirv * (i * segment + dash_length)
            points.append(s)
            points.append(e)
        tail_start = count * segment
        if tail_start < dist:
            s = start + dirv * tail_start
            e = start + dirv * min(tail_start + dash_length, dist)
            points.append(s)
            points.append(e)
        if not points:
            return None
        return np.array(points)
