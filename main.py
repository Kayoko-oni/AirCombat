import math
import os
import random
import sys
import time
from dataclasses import fields
from pathlib import Path

import yaml

from Controller.collision_handler import detect_collisions, resolve_collisions, is_offensive_type
from Controller.swarm_control import SwarmController
from drones.offensive.attack_drone import AttackDrone
from drones.offensive.tank_drone import TankDrone
from drones.offensive.anti_radiation_drone import AntiRadiationDrone
from drones.defensive.scout_drone import ScoutDrone
from drones.defensive.interceptor_drone import InterceptorDrone
from drones.factory import (
    create_drone_team, create_attack_drone, create_tank_drone,
    create_anti_radiation_drone,
    create_interceptor_drone, create_scout_drone,
)
from Controller.single_control import chase_target, chase_point, move_drone, PathFollower, _AVOID_STATS
from utils.logger import get_logger
from base.base_manager import BaseManager
from base.radar_facility import build_radars, alive_radars, pick_radar_target, RadarFacility

LOGGER = get_logger(__name__)

# S6.9a：每局清零的击杀统计（评估器读 run_simulation 的返回值）
_KILL_STATS = {"attacker": 0, "defender": 0}

# ── S5a：地面雷达设施（本阶段只部署与访问，不接探测/渲染/ARD）──
_RADARS: list = []


def init_radars(config: dict, map_grid=None, base_position=None, surface=None) -> list:
    """每局重建雷达部署；雷达只落在基地 150–450 m 的空地上（有 surface 时按地表）。"""
    global _RADARS
    base = base_position or config.get("base", {}).get("position", [0.0, 0.0, 0.0])
    water = float(((config.get("visual") or {}).get("water_level")) or 0.0)
    _RADARS = build_radars(config, base, map_grid=map_grid, surface=surface, water_level=water)
    LOGGER.info("Radars deployed: %s",
                [f"{r.name}@{[round(v, 1) for v in r.position[:2]]}" for r in _RADARS])
    return _RADARS


def get_radars() -> list:
    return _RADARS


def _alive_radar_list() -> list:
    return alive_radars(_RADARS)

# ======================================================================
# Open3D 0.19 的 Filament GUI 在 Wayland 下创建窗口会段错误：
# 窗口未正确映射 -> framebuffer 尺寸为 0 -> 相机投影参数非法
# -> filament::FCamera::setProjection 前置条件失败。
# 这里在导入 Open3D 之前强制其回退到 X11（XWayland）。
# 仅 Linux + Wayland 生效；Windows / macOS 没有 Wayland，整段逻辑自动跳过。
# ======================================================================
_WAYLAND_FALLBACK_RUNTIME_DIR = "/tmp/aircombat_x11_runtime"


def _force_x11_backend_on_wayland() -> None:
    """在 Wayland 会话下强制 Open3D 使用 X11(XWayland) 后端。

    Open3D 0.19 的 Filament GUI 在 Wayland 下调用 ``create_window()`` 时，
    窗口无法正确映射，导致 framebuffer 尺寸为 0、相机投影参数非法，
    最终触发段错误。移除 ``WAYLAND_DISPLAY`` 并让 ``XDG_RUNTIME_DIR``
    指向不含 Wayland socket 的目录后，GLFW 会自动回退到 X11。

    Windows / macOS 不存在 Wayland，函数立即返回，不产生任何副作用。
    """
    if not sys.platform.startswith("linux"):
        return
    if not os.environ.get("WAYLAND_DISPLAY"):
        return

    try:
        os.makedirs(_WAYLAND_FALLBACK_RUNTIME_DIR, exist_ok=True)
    except OSError as exc:
        LOGGER.warning(
            "Cannot create X11 fallback runtime dir %s: %s",
            _WAYLAND_FALLBACK_RUNTIME_DIR, exc,
        )
        return

    os.environ.pop("WAYLAND_DISPLAY", None)
    os.environ["XDG_RUNTIME_DIR"] = _WAYLAND_FALLBACK_RUNTIME_DIR
    LOGGER.info(
        "Wayland detected: forcing Open3D to X11 backend (XDG_RUNTIME_DIR=%s)",
        _WAYLAND_FALLBACK_RUNTIME_DIR,
    )


_force_x11_backend_on_wayland()

# ======================================================================
# 无人机名字必须进程内唯一：它同时被用作 Open3D 场景图键名
# （drone_/trail_/assign_/effect_ 前缀）、任务分配字典键、特效去重集合。
# 早期用 random.randint(100, 999) 生成，实测 95 架即出现重名，会导致
# 几何体互相覆盖、爆炸特效丢失、auction 分配结果互相覆盖。改为按前缀递增。
# ======================================================================
_DRONE_NAME_SEQ: dict = {}


def _make_drone_name(prefix: str) -> str:
    """生成进程内唯一的无人机名字。

    Args:
        prefix: 机型前缀，如 ``"Interceptor"``、``"Attack"``。

    Returns:
        形如 ``"Interceptor-1"`` 的名字，同一前缀内编号递增。
    """
    seq = _DRONE_NAME_SEQ.get(prefix, 0) + 1
    _DRONE_NAME_SEQ[prefix] = seq
    return f"{prefix}-{seq}"


def _reset_drone_name_seq() -> None:
    """重置名字计数器，使每次仿真运行的编号都从 1 开始。"""
    _DRONE_NAME_SEQ.clear()


# 全局变量，用于存储 Open3D 显示对象，如果导入失败则为 None
Open3DDisplay = None
OPEN3D_IMPORT_ERROR = None

try:
    from Visual.open3d_display import Open3DDisplay
except Exception as exc:
    OPEN3D_IMPORT_ERROR = exc
    LOGGER.warning("Open3D visualization not available: %s", exc)


def _deep_merge(base: dict, overlay: dict) -> dict:
    """递归合并：dict 逐键合并，其它类型直接覆盖（返回新 dict，不改入参）。"""
    out = dict(base)
    for key, value in overlay.items():
        if isinstance(value, dict) and isinstance(out.get(key), dict):
            out[key] = _deep_merge(out[key], value)
        else:
            out[key] = value
    return out


# S8b-4c：场景补丁必须显式包含这些键（防止参数串用/漏写）
_SCENE_REQUIRED = (
    ("scene", "name"),
    ("visual", "background_backend"),
    ("visual", "background_asset"),
    ("visual", "background_extent"),
    ("base", "position"),
    ("simulation", "spawn_band"),
    ("simulation", "spawn_altitude"),
)


def _get_path(data: dict, path: tuple):
    cur = data
    for key in path:
        if not isinstance(cur, dict) or key not in cur:
            return None
        cur = cur[key]
    return cur


_SCENE_LOGGED = False


_SCENE_REQUIRED_BASE = (("scene", "name"),
                        ("visual", "background_backend"),
                        ("visual", "background_asset"),
                        ("visual", "background_extent"))


def _missing_scene_keys(overlay: dict) -> list:
    scene = overlay.get("scene") or {}
    required = list(_SCENE_REQUIRED_BASE)
    if not scene.get("scale_auto"):
        required += [("base", "position"), ("simulation", "spawn_band"),
                     ("simulation", "spawn_altitude")]
    return [".".join(p) for p in required if _get_path(overlay, p) is None]


def load_config(path: Path, *, scene: str | None = None) -> dict:
    """加载 YAML 配置；若设置 AIRCOMBAT_SCENE，则校验并叠加 scenes/<name>.yaml。"""
    with path.open("r", encoding="utf-8") as handle:
        config = yaml.safe_load(handle) or {}
    # Explicit selection always starts with clean base settings, even when
    # a different startup scene is set in the environment.
    if scene is None:
        scene = os.environ.get("AIRCOMBAT_SCENE", "").strip()
    if scene == "city" and not (path.parent / "scenes" / "city.yaml").exists():
        scene = ""
    if scene:
        overlay_path = path.parent / "scenes" / f"{scene}.yaml"
        if not overlay_path.exists():
            raise FileNotFoundError(
                f"AIRCOMBAT_SCENE={scene!r} but overlay not found: {overlay_path}")
        with overlay_path.open("r", encoding="utf-8") as handle:
            overlay = yaml.safe_load(handle) or {}
        missing = _missing_scene_keys(overlay)
        if missing:
            raise ValueError(
                f"scene overlay {overlay_path} missing required keys: {', '.join(missing)}")
        config = _deep_merge(config, overlay)
        global _SCENE_LOGGED   # S8b-4c-1：一个进程只打印一次
        if not _SCENE_LOGGED:
            _SCENE_LOGGED = True
            if (config.get("scene") or {}).get("scale_auto"):
                LOGGER.info("[Scene] name=%s asset=%s extent=%s scale_auto=True",
                            config.get("scene", {}).get("name"),
                            config.get("visual", {}).get("background_asset"),
                            config.get("visual", {}).get("background_extent"))
            else:
                LOGGER.info("[Scene] name=%s asset=%s extent=%s base=%s spawn_band=%s spawn_altitude=%s",
                            config.get("scene", {}).get("name"),
                            config.get("visual", {}).get("background_asset"),
                            config.get("visual", {}).get("background_extent"),
                            config.get("base", {}).get("position"),
                            config.get("simulation", {}).get("spawn_band"),
                            config.get("simulation", {}).get("spawn_altitude"))
    return config


def _find_free_near(grid, cx, cy, max_r, clearance: int = 1):
    """在 max_r 内找离 (cx, cy) 最近的无障碍格；clearance=1 要求 3×3 全空，0 只看本格。"""
    if grid is None:
        return (cx, cy)
    try:
        gx0, gy0 = grid.world_to_grid(cx, cy)
        cell = float(grid.cell_size)
        r_cells = int(max_r / cell) + 1
        best, best_d2 = None, None
        for dx in range(-r_cells, r_cells + 1):
            for dy in range(-r_cells, r_cells + 1):
                gx, gy = gx0 + dx, gy0 + dy
                if not (0 <= gx < grid.width and 0 <= gy < grid.height):
                    continue
                free = True
                if clearance and clearance > 0:
                    for nx in (gx - 1, gx, gx + 1):
                        for ny in (gy - 1, gy, gy + 1):
                            if (0 <= nx < grid.width and 0 <= ny < grid.height
                                    and grid.is_grid_occupied(nx, ny)):
                                free = False
                                break
                        if not free:
                            break
                else:
                    free = not grid.is_grid_occupied(gx, gy)
                if not free:
                    continue
                x, y = grid.grid_to_world(gx, gy)
                d2 = (float(x) - cx) ** 2 + (float(y) - cy) ** 2
                if best is None or d2 < best_d2:
                    best, best_d2 = (float(x), float(y)), d2
        if best is None or best_d2 is None or best_d2 > max_r ** 2:
            return (cx, cy)
        return best
    except Exception:
        return (cx, cy)


def _apply_scene_scale(config: dict, grid, base_manager, surface=None) -> None:
    """S8b-4f：按背景尺度自动生成基地/出生带/雷达距离/出生高度（scene.scale_auto）。"""
    scene = config.get("scene") or {}
    if not scene.get("scale_auto"):
        return
    extent = float((config.get("visual") or {}).get("background_extent", 1000.0) or 1000.0)
    sim_cfg = config.setdefault("simulation", {})
    # 1) 用障碍格的世界 bbox（而不是 extent/2）
    xmin = xmax = ymin = ymax = None
    try:
        idx = grid.obstacle_grid.nonzero()
        if len(idx[0]):
            gx0, gx1 = int(idx[0].min()), int(idx[0].max())
            gy0, gy1 = int(idx[1].min()), int(idx[1].max())
            xmin, ymin = grid.grid_to_world(gx0, gy0)
            xmax, ymax = grid.grid_to_world(gx1, gy1)
    except Exception:
        xmin = xmax = ymin = ymax = None
    if xmin is None:   # 没有障碍格时退回以中心为单位的方框
        half = 0.5 * extent
        xmin, xmax, ymin, ymax = -half, half, -half, half
    cx, cy = (xmin + xmax) / 2.0, (ymin + ymax) / 2.0
    hx, hy = (xmax - xmin) / 2.0, (ymax - ymin) / 2.0
    r_small = max(1.0, min(hx, hy))

    # 2) 基地：surface_placement 优先按地形表面；auto_base=false 保留显式坐标；否则找空地
    R = extent / 2.0
    auto_base = bool(scene.get("auto_base", True))
    ground_z = float(((config.get("visual") or {}).get("ground_z")) or 0.0)
    if bool(scene.get("surface_placement", False)) and surface is not None and surface.valid:
        water = float(((config.get("visual") or {}).get("water_level")) or 0.0)
        up_thr = math.cos(math.radians(30.0))
        bx = by = bz = None
        best_d2 = None
        for gx in range(surface.w):
            for gy in range(surface.h):
                hz = float(surface.max_z[gx, gy])
                if hz <= water + 2.0:
                    continue
                if float(surface.normal_up[gx, gy]) < up_thr:
                    continue
                # S9b-3 修复：整格在水面以上，且格内高差 <=4 m（避免悬崖/水边悬空）
                if float(surface.min_z[gx, gy]) <= water + 2.0:
                    continue
                if float(surface.max_z[gx, gy]) - float(surface.min_z[gx, gy]) > 4.0:
                    continue
                hz = 0.5 * (float(surface.max_z[gx, gy]) + float(surface.min_z[gx, gy]))
                x = surface.min_x + (gx + 0.5) * surface.cell
                y = surface.min_y + (gy + 0.5) * surface.cell
                d2 = (x - cx) ** 2 + (y - cy) ** 2
                if best_d2 is None or d2 < best_d2:
                    best_d2, bx, by, bz = d2, x, y, hz
        if bx is not None:
            config.setdefault("base", {})["position"] = [bx, by, bz]
            if base_manager is not None:
                base_manager.position = [bx, by, bz]
            LOGGER.info("[SceneScale] base_surface=[%.1f, %.1f, %.1f] normal=%.2f",
                        bx, by, bz, float(surface.normal_up_at(bx, by)))
            auto_base = False
    if auto_base:
        bx, by = cx, cy
        for _frac in (0.1, 0.2, 0.4, 0.8, 1.0):
            bx, by = _find_free_near(grid, cx, cy, _frac * R, clearance=0)
            if (bx, by) != (cx, cy):
                break
        config.setdefault("base", {})["position"] = [bx, by, ground_z]
        if base_manager is not None:
            base_manager.position = [bx, by, ground_z]
    else:
        _bp = list((config.get("base") or {}).get("position", [0.0, 0.0, 0.0]))
        bx, by = float(_bp[0]), float(_bp[1])
        if base_manager is not None:
            base_manager.position = list(_bp)

    # 3) 出生带：bbox 外 margin~2*margin 的一圈
    margin = 0.03 * extent
    sim_cfg["spawn_rect"] = [xmin, xmax, ymin, ymax, margin]

    # 4) 雷达距离
    radar = config.setdefault("radar", {})
    radar["base_distance_min"] = 0.15 * r_small
    radar["base_distance_max"] = 0.45 * r_small

    # 5) 出生高度
    try:
        max_h = float(grid.obstacle_height.max()) if grid is not None else 0.0
    except Exception:
        max_h = 0.0
    if bool(scene.get("auto_alt", True)):
        alt = [max(10.0, 0.08 * max_h), max(30.0, 0.30 * max_h)]
        sim_cfg["spawn_altitude"] = alt
    else:
        alt = list(sim_cfg.get("spawn_altitude", [100.0, 250.0]))

    LOGGER.info("[SceneScale] bbox=[%.0f, %.0f, %.0f, %.0f] base=[%.0f, %.0f] "
                "spawn_rect=[%.0f, %.0f, %.0f, %.0f, %.0f] radar=[%.1f, %.1f] alt=[%.0f, %.0f]",
                xmin, xmax, ymin, ymax, bx, by,
                xmin, xmax, ymin, ymax, margin,
                radar["base_distance_min"], radar["base_distance_max"], alt[0], alt[1])


def _is_offensive(drone):
    """ 判断无人机是否是进攻方"""
    return is_offensive_type(drone.drone_type)


def _find_nearest_opponent(drone, candidates):
    """ 寻找最近的敌人, 传入代表自己的实例(drone), 与可能要追逐的“候选”的敌方无人机的列表candidates"""
    best = None
    best_dist = float("inf")
    for other in candidates:
        if other is drone or not other.is_alive():
            continue
        dist = sum((p - q) ** 2 for p, q in zip(drone.position, other.position))
        if dist < best_dist:
            best_dist = dist
            best = other
    #初始化最佳敌人为None
    #初始化最佳距离为无穷大
    #遍历候选无人机列表candidates
        #跳过自己与已坠毁的无人机
        #遍历所有其它无人机单位, 找到与自己距离最短的那个, 最终将其标记为best
    #返回与自己距离最短的无人机实例(best)
    return best


_ASSIGNMENT_CONFIG = None
_OFFENSIVE_AVOID_SETTINGS = {
    "enabled": True,
    "low_altitude_threshold": 30.0,
    "corridor_cells": 1,
    "sample_count": 8,
}

# ====== S6a：雷达 / 侦察机探测（不再有"全可见"兜底）======
_SCOUT_DETECT_RADIUS = 500.0
_DEFENSE_PATROL_RADIUS = 120.0      # S9b：无目标防守方巡逻半径
_DEFENSE_INTERCEPT_RADIUS = 250.0   # S9b：无目标防守方近距拦截半径
_SCOUT_RATIO_WHEN_ALL_DOWN = 0.20


def _radar_visible(attackers: list) -> list:
    """被任一存活雷达覆盖的进攻方；雷达全毁返回空表。"""
    radars = _alive_radar_list()
    if not radars:
        return []
    return [a for a in attackers if any(r.covers(a.position) for r in radars)]


def _scout_visible(attackers: list, defensive: list) -> list:
    """被任一存活侦察机探测半径覆盖的进攻方。"""
    scouts = [d for d in defensive if d.drone_type == "ScoutDrone" and d.is_alive()]
    if not scouts:
        return []
    r2 = _SCOUT_DETECT_RADIUS ** 2
    out = []
    for a in attackers:
        if any((a.position[0] - s.position[0]) ** 2 +
               (a.position[1] - s.position[1]) ** 2 <= r2 for s in scouts):
            out.append(a)
    return out


def _scout_probability() -> float:
    """侦察机生成比例：随雷达损毁率线性爬升（全活 0，全毁 _SCOUT_RATIO_WHEN_ALL_DOWN）。"""
    total = len(get_radars())
    if total <= 0:
        return 1.0
    destroyed = total - len(_alive_radar_list())
    return _SCOUT_RATIO_WHEN_ALL_DOWN * destroyed / total


# ---------------------------------------------------------------------------
# CBS 路径规划节流
# ---------------------------------------------------------------------------
# 背景：cbs_plan_paths 默认单次规划时间上限为 2 秒，而 update_chase_strategy
# 每帧都会触发一次规划，导致帧率被压缩到 1~2 FPS。这里做两层约束：
#   1) 缩小单次规划的时间预算（_CBS_TIME_LIMIT_MS）；
#   2) 限制规划触发频率（_CBS_MIN_INTERVAL_SECONDS），间隔内退化为直接追逐。
_CBS_MIN_INTERVAL_SECONDS = 0.4
# 实测 300/500ms 与 150ms 的 CBS 失败率几乎相同（97%/94%/97%），
# 原因是 cbs_plan_paths 的 max_agents=6 上限与 CBS 组合爆炸，
# 与时间预算无关；因此在路径规划侧修复前，取更省时的 150ms。
_CBS_TIME_LIMIT_MS = 150
# 连续失败熔断：CBS 在当前场景成功率低于 5%，而每次失败尝试仍会阻塞
# _CBS_TIME_LIMIT_MS 毫秒，造成规律性卡顿。连续失败达到阈值后静默退避，
# 由防守方回落到直线追逐，避免持续空转。
_CBS_MAX_CONSECUTIVE_FAILURES = 3
_CBS_FAILURE_BACKOFF_SECONDS = 3.0
# cbs_plan_paths 在 agents 数 > max_agents 时直接返回空列表；pairs 实测均值 9.9、
# 最大 19，全量传入会导致 55% 的调用被直接丢弃。必须先截断到该规模。
_CBS_MAX_AGENTS = 6

# S6.9b：进攻方 A* 重规划冷却（仿真时间）
_LIGHT_PLAN_COOLDOWN = 0.5    # 秒
_LIGHT_PLAN_GOAL_EPS = 10.0   # 米
_LIGHT_PLAN_STATS = {"hit": 0, "g1": 0, "g2": 0}
_cbs_last_plan_time = 0.0
_cbs_failure_count = 0
_cbs_backoff_until = 0.0


def _reset_cbs_throttle() -> None:
    """重置 CBS 节流与失败熔断状态（供单元测试使用）。"""
    global _cbs_last_plan_time, _cbs_failure_count, _cbs_backoff_until
    _cbs_last_plan_time = 0.0
    _cbs_failure_count = 0
    _cbs_backoff_until = 0.0


def _cbs_plan_allowed(
    now: float | None = None,
    min_interval: float = _CBS_MIN_INTERVAL_SECONDS,
) -> bool:
    """判断当前时刻是否允许触发一次 CBS 路径规划。

    通过记录上次规划的时间戳实现节流；间隔内的调用返回 False，
    由调用方走原有的直接追逐回退分支，不引入新的状态。

    Args:
        now: 当前时间戳；为 None 时使用 time.perf_counter()。
        min_interval: 两次规划之间的最小间隔（秒）。

    Returns:
        True 表示允许本次规划（并更新上次规划时间）；False 表示应跳过。
    """
    global _cbs_last_plan_time
    current = time.perf_counter() if now is None else now
    if current < _cbs_backoff_until:
        return False
    if current - _cbs_last_plan_time < min_interval:
        return False
    _cbs_last_plan_time = current
    return True


def _note_cbs_result(success: bool, now: float | None = None) -> None:
    """记录一次 CBS 规划结果，连续失败达阈值后进入退避期。

    Args:
        success: 本次规划是否产出至少一条有效路径。
        now: 当前时间戳；为 None 时使用 ``time.perf_counter()``。
    """
    global _cbs_failure_count, _cbs_backoff_until
    if success:
        _cbs_failure_count = 0
        _cbs_backoff_until = 0.0
        return
    _cbs_failure_count += 1
    if _cbs_failure_count >= _CBS_MAX_CONSECUTIVE_FAILURES:
        current = time.perf_counter() if now is None else now
        _cbs_backoff_until = current + _CBS_FAILURE_BACKOFF_SECONDS
        _cbs_failure_count = 0


# ---------------------------------------------------------------------------
# 任务分配节流
# ---------------------------------------------------------------------------
# 背景：greedy_assignment 每帧（30 Hz）重算一次，但实测 76.2% 的相邻帧分配
# 结果完全相同，平均每帧仅 0.47 架防守方切换目标；拍卖因此占了整帧耗时的
# 约 50%。这里把「决策频率」降到 4 Hz，同时用事件触发保证响应性：
#   - 目标被摧毁        -> 立即重算（避免追击已死亡目标）
#   - 进攻方集合变化    -> 立即重算（新目标需要被分配）
#   - 防守方集合变化    -> 立即重算（新补充的防守方需要被分配）
# 控制回路（chase_target / move_drone / CBS）仍以 30 Hz 运行，不受影响。
_ASSIGNMENT_MIN_INTERVAL_SECONDS = 0.25

_assignment_cache: dict = {
    "time": 0.0,              # 上次实际重算完成的时刻（perf_counter）
    "assignment": {},         # {防守方名: 目标对象或 None}
    "defender_names": frozenset(),
    "attacker_names": frozenset(),
}


def _reset_assignment_throttle() -> None:
    """重置任务分配节流状态（供单元测试与多次仿真复用）。"""
    from algorithms.auction_assign import reset_assignment_history
    reset_assignment_history()
    _assignment_cache["time"] = 0.0
    _assignment_cache["assignment"] = {}
    _assignment_cache["defender_names"] = frozenset()
    _assignment_cache["attacker_names"] = frozenset()


def _assignment_needs_refresh(
    free_defenders: list,
    visible_offensive: list,
    now: float | None = None,
    min_interval: float = _ASSIGNMENT_MIN_INTERVAL_SECONDS,
) -> bool:
    """判断当前帧是否需要重新运行任务分配。

    只有以下任一条件成立时才重算，否则复用上一轮的分配结果：

    1. 尚无缓存结果；
    2. 距上次重算已超过 ``min_interval``（时间兜底）；
    3. 缓存中的任一目标已不存活（事件触发）；
    4. 进攻方名称集合发生变化（事件触发）；
    5. 防守方名称集合发生变化（事件触发）。

    Args:
        free_defenders: 当前可参与分配的防守方列表。
        visible_offensive: 当前可见的进攻方列表。
        now: 当前时间戳；为 None 时使用 ``time.perf_counter()``。
        min_interval: 两次重算之间的最小间隔（秒）。

    Returns:
        True 表示需要重算；False 表示可以复用缓存。
    """
    cache = _assignment_cache
    if not cache["assignment"]:
        return True

    current = time.perf_counter() if now is None else now
    if current - cache["time"] >= min_interval:
        return True

    # 目标已摧毁：复用旧分配会让防守方追击空气。
    for target in cache["assignment"].values():
        if target is not None and not target.is_alive():
            return True

    if frozenset(d.name for d in free_defenders) != cache["defender_names"]:
        return True
    if frozenset(a.name for a in visible_offensive) != cache["attacker_names"]:
        return True

    return False


def _refresh_radar_targets(offensive: list) -> None:
    """S5b：每帧为雷达攻击机锁定最近存活雷达；没有雷达则退回打基地。"""
    alive = _alive_radar_list()
    for d in offensive:
        if not isinstance(d, AntiRadiationDrone) or not d.is_alive():
            continue
        current = getattr(d, "radar_target", None)
        if alive and (current is None or not current.is_alive()):
            d.assign_radar(pick_radar_target(alive, d.position))
        elif not alive:
            d.assign_radar(None)


def update_chase_strategy(drones, offensive_target_point, assignment_cfg=None, map_grid=None,
                          base_position=None, sim_time=None, plan_speed=30.0, traffic=None, swarm=None):
    """输入一个无人机实例列表, 让防守方追击根据任务分配得到的目标进攻方, 进攻方追击传入的offensive_target_point

    参数说明：
    - drones: 无人机实例列表
    - offensive_target_point: 进攻方的公共目标点(即基地坐标)
    - assignment_cfg: 任务分配配置
    - traffic: 批量高度场规划器。未传入时沿用旧版二维 CBS 与逐机跟踪。
    - swarm: 当前场景的编队与留守状态，随本局结束释放。
    - base_position: 基地坐标 [x,y,z]，用于感知屏蔽计算（屏蔽扇区原点 + 防守方派遣起点）

    兼容性：当 map_grid 为 None 时，退化为原有的直接追逐逻辑。
    """
    current_time = sim_time if sim_time is not None else time.perf_counter()
    if not hasattr(update_chase_strategy, "_last_cbs_time"):
        update_chase_strategy._last_cbs_time = -1e9
        update_chase_strategy._last_cbs_paths = None
        update_chase_strategy._last_cbs_signature = None
    if current_time < update_chase_strategy._last_cbs_time:
        update_chase_strategy._last_cbs_time = -1e9
        update_chase_strategy._last_cbs_paths = None
        update_chase_strategy._last_cbs_signature = None
    CBS_REPLAN_INTERVAL = 1.0

    if base_position is None:
        base_position = [0.0, 0.0, 0.0]

    offensive = [d for d in drones if _is_offensive(d) and d.is_alive()]
    defensive = [d for d in drones if not _is_offensive(d) and d.is_alive()]
    barrier = traffic is not None and swarm is not None and swarm.barrier
    if traffic is not None and swarm is not None:
        swarm.play_dodges(offensive, defensive, current_time, offensive_target_point)

    # 清理之前的分配标记
    for dd in defensive:
        try:
            dd._assigned_target = None
            dd._guard_post = None
        except Exception:
            pass
    #先将无人机列表中的所有实例遍历, 将它们分为offensive和defensive两个列表
    # 进攻方：优先尝试轻量避障——若与目标在 XY 投影上不可直达，则用单体 A* 规划并追踪第一航点
    def _needs_obstacle_aware_path(pos, target, grid) -> bool:
        settings = _OFFENSIVE_AVOID_SETTINGS or {}
        if not settings.get("enabled", True):
            return False
        low_alt = float(settings.get("low_altitude_threshold", 30.0))
        if min(float(pos[2]), float(target[2])) > low_alt:
            return False
        if grid is None or not hasattr(grid, "world_to_grid") or not hasattr(grid, "obstacle_grid"):
            return False
        sample_count = max(2, int(settings.get("sample_count", 8)))
        corridor = max(0, int(settings.get("corridor_cells", 1)))
        dx = float(target[0]) - float(pos[0])
        dy = float(target[1]) - float(pos[1])
        for i in range(sample_count + 1):
            t = i / sample_count
            x = float(pos[0]) + dx * t
            y = float(pos[1]) + dy * t
            gx, gy = grid.world_to_grid(x, y)
            for ox in range(-corridor, corridor + 1):
                for oy in range(-corridor, corridor + 1):
                    nx = gx + ox
                    ny = gy + oy
                    if 0 <= nx < grid.width and 0 <= ny < grid.height:
                        if grid.obstacle_grid[nx, ny]:
                            return True
        return False

    _refresh_radar_targets(offensive)
    orders = swarm.advance_squads(current_time) if traffic is not None and swarm else {}
    for drone in offensive:
        # S5b：雷达攻击机贴近目标雷达即撞击，随后本帧不再行动
        if isinstance(drone, AntiRadiationDrone):
            radar = getattr(drone, "radar_target", None)
            if drone.try_hit_radar():
                if radar is not None and not radar.is_alive():
                    LOGGER.info("Radar %s destroyed by %s", radar.name, drone.name)
                elif radar is not None:
                    LOGGER.info("Radar %s hit by %s (hp=%.0f)", radar.name, drone.name, radar.health)
                continue
        drone_target = offensive_target_point
        if isinstance(drone, AntiRadiationDrone):
            tp = drone.target_position
            if tp is not None:
                drone_target = tp
        if traffic is not None:
            if drone.name in orders:
                waypoint, pace = orders[drone.name]
                traffic.request(drone, waypoint, 0, cruise_speed=pace)
            else:
                traffic.request(drone, drone_target, 0)
            continue
        used_light_plan = False
        if map_grid is not None:
            try:
                from algorithms.cbs_pathplan import line_of_sight_world, a_star_plan_world
            except Exception:
                line_of_sight_world = None
                a_star_plan_world = None

            try:
                pos = tuple(drone.position[:3])
                cache = getattr(drone, "_light_plan_cache", None)
                hit = False
                if cache is not None:
                    c_t, c_goal, c_wp, c_pos = cache
                    if (current_time - c_t) < _LIGHT_PLAN_COOLDOWN and \
                       ((c_goal[0] - drone_target[0]) ** 2 +
                        (c_goal[1] - drone_target[1]) ** 2) < _LIGHT_PLAN_GOAL_EPS ** 2:
                        hit = True
                        # G1：被挤进建筑内部（低于 roof+5）→ 作废缓存
                        if map_grid.is_occupied(pos[0], pos[1]):
                            roof = float(map_grid.get_max_height_at_world(pos[0], pos[1]))
                            if pos[2] < roof + 5.0:
                                hit = False
                                _LIGHT_PLAN_STATS["g1"] += 1
                        # G2：超过 0.25 s 且几乎没动 → 判定卡住，作废缓存
                        if hit and (current_time - c_t) >= 0.25:
                            if ((pos[0] - c_pos[0]) ** 2 + (pos[1] - c_pos[1]) ** 2) < 1.0:
                                hit = False
                                _LIGHT_PLAN_STATS["g2"] += 1
                if hit:
                    chase_point(drone, cache[2], map_grid=None)
                    used_light_plan = True
                    _LIGHT_PLAN_STATS["hit"] += 1
                else:
                    needs_plan = False
                    if line_of_sight_world is not None and not line_of_sight_world(pos, drone_target, map_grid):
                        needs_plan = True
                    if not needs_plan and _needs_obstacle_aware_path(pos, drone_target, map_grid):
                        needs_plan = True
                    if needs_plan:
                        if a_star_plan_world is not None:
                            path = a_star_plan_world(pos, drone_target, map_grid, max_time_ms=50)
                            if path:
                                try:
                                    drone._avoid_path = path
                                    drone._avoid_idx = 1 if len(path) > 1 else 0
                                    next_wp = path[drone._avoid_idx]
                                    drone._light_plan_cache = (current_time, tuple(drone_target[:3]),
                                                               tuple(next_wp[:3]), pos)
                                    chase_point(drone, next_wp, map_grid=None)
                                    used_light_plan = True
                                except Exception:
                                    used_light_plan = False
            except Exception:
                used_light_plan = False

        if not used_light_plan:
            chase_point(drone, drone_target, map_grid=map_grid)

    # -------- 防守方行为 --------
    if not defensive:
        if barrier:
            swarm.dispatch([], [], base_position, {})
            swarm.cover([], base_position)
        return

    # S4：所有防守方都参与常规分配
    free_defenders = list(defensive)

    # S6a：可见 = 雷达覆盖 ∪ 侦察机探测（按 id 去重；两者都无则失明）
    _seen = set(id(a) for a in _radar_visible(offensive)) | set(
        id(a) for a in _scout_visible(offensive, defensive))
    visible_offensive = [d for d in offensive if id(d) in _seen and d.is_alive()]
    if barrier:
        # Remove both sides of each local pairing from the regular auction.
        free_defenders, visible_offensive, local = swarm.dispatch(
            defensive, visible_offensive, base_position, _assignment_cache["assignment"])
        for d in defensive:
            target = local.get(d.name)
            if target is not None:
                d._assigned_target = target
                traffic.request(d, target.position, 1, target=target)

    # 拦截机优先分配 EW 无人机（干扰加权）
    if visible_offensive and free_defenders:
        from algorithms.auction_assign import ImprovedAuctionConfig, greedy_assignment

        if assignment_cfg is None:
            assignment_cfg = ImprovedAuctionConfig()
        if _assignment_needs_refresh(free_defenders, visible_offensive, now=current_time):
            _assignment_cache["assignment"] = greedy_assignment(
                free_defenders,
                visible_offensive,
                config=assignment_cfg,
                map_grid=map_grid,
            )
            # 记录的是「完成时刻」，分配本身的耗时不会导致下一轮提前触发。
            _assignment_cache["time"] = current_time
            _assignment_cache["defender_names"] = frozenset(d.name for d in free_defenders)
            _assignment_cache["attacker_names"] = frozenset(a.name for a in visible_offensive)
        assignment = _assignment_cache["assignment"]
        name_to_defender = {d.name: d for d in free_defenders}
        pairs = []
        defenders_order = []
        for def_name, target in assignment.items():
            defender = name_to_defender.get(def_name)
            if defender is None:
                continue
            if target is not None:
                try:
                    defender._assigned_target = target
                except Exception:
                    pass
                goal_pos = target.position if hasattr(target, "position") else None
                if goal_pos is not None:
                    pairs.append((defender, goal_pos))
                    defenders_order.append(defender)
                else:
                    chase_target(defender, target)
            else:
                try:
                    defender._assigned_target = None
                except Exception:
                    pass
                if traffic is None:
                    defender.set_velocity([0.0, 0.0, 0.0])

        if traffic is not None:
            for defender, goal in pairs:
                traffic.request(defender, goal, 1, target=defender._assigned_target)
        elif map_grid is not None and pairs:
            signature = tuple(
                (d.name, getattr(getattr(d, "_assigned_target", None), "name", None))
                for d in defenders_order
            )
            plans = getattr(update_chase_strategy, "_last_cbs_paths", None)
            need_replan = (
                plans is None
                or (current_time - update_chase_strategy._last_cbs_time) >= CBS_REPLAN_INTERVAL
                or signature != update_chase_strategy._last_cbs_signature
            )
            paths_updated = False
            if need_replan and _cbs_plan_allowed(now=current_time):
                try:
                    from algorithms.cbs_pathplan import cbs_plan_schedules
                    plan_pairs = pairs[:_CBS_MAX_AGENTS]
                    plan_inputs = [(p[0], p[1]) for p in plan_pairs]
                    tick_seconds = (float(map_grid.cell_size) / plan_speed
                                    if plan_speed > 0 else 0.5)
                    plans = cbs_plan_schedules(
                        plan_inputs,
                        map_grid=map_grid,
                        max_agents=_CBS_MAX_AGENTS,
                        time_limit_ms=_CBS_TIME_LIMIT_MS,
                        tick_seconds=tick_seconds,
                    )
                except Exception:
                    plans = []
                _note_cbs_result(bool(plans), now=current_time)
                update_chase_strategy._last_cbs_time = current_time
                update_chase_strategy._last_cbs_paths = plans
                update_chase_strategy._last_cbs_signature = signature
                paths_updated = True

            if plans:
                for defender, plan in zip(defenders_order, plans):
                    target_obj = assignment.get(defender.name)
                    if not plan:
                        defender._path_follower = None
                        defender._cbs_path = None
                        defender._cbs_goal = None
                        if target_obj is not None:
                            chase_target(defender, target_obj)
                        continue
                    points, times = plan
                    follower = getattr(defender, "_path_follower", None)
                    if paths_updated:
                        if follower is None:
                            follower = PathFollower(defender, plan_speed=plan_speed)
                            defender._path_follower = follower
                        follower.set_path(points, current_time, times=times)
                        try:
                            defender._cbs_path = points
                            defender._cbs_goal = points[-1]
                        except Exception:
                            pass
                    elif follower is None and target_obj is not None:
                        chase_target(defender, target_obj)
                # 超出 CBS 覆盖范围的防守方走直接追逐
                for defender in defenders_order[len(plans):]:
                    defender._path_follower = None   # 掉出本轮计划即清，避免沿旧路径飞
                    defender._cbs_path = None
                    defender._cbs_goal = None
                    target_obj = assignment.get(defender.name)
                    if target_obj is not None:
                        chase_target(defender, target_obj)
                    else:
                        defender.set_velocity([0.0, 0.0, 0.0])
            else:
                for def_name, target in assignment.items():
                    defender = name_to_defender.get(def_name)
                    if defender is None:
                        continue
                    defender._path_follower = None
                    defender._cbs_path = None
                    defender._cbs_goal = None
                    if target is not None:
                        chase_target(defender, target)
                    else:
                        defender.set_velocity([0.0, 0.0, 0.0])
        else:
            for def_name, target in assignment.items():
                defender = name_to_defender.get(def_name)
                if defender is None:
                    continue
                defender._path_follower = None
                defender._cbs_path = None
                defender._cbs_goal = None
                if target is not None:
                    chase_target(defender, target)
                else:
                    defender.set_velocity([0.0, 0.0, 0.0])
    elif free_defenders and traffic is None:
        for defender in free_defenders:
            defender.set_velocity([0.0, 0.0, 0.0])

    # S9a：未分配目标的防守方——250 m 内追最近可见进攻方，否则绕基地巡逻
    _unassigned = [d for d in defensive
                   if d.is_alive()
                   and getattr(d, "_assigned_target", None) is None
                   and getattr(d, "_path_follower", None) is None]
    if barrier:
        posts = swarm.cover(_unassigned, base_position)
        for d in _unassigned:
            d._guard_post = posts[d.name]
            traffic.request(d, d._guard_post, 1)
        return
    if _unassigned and base_position is not None:
        _patrol_r = _DEFENSE_PATROL_RADIUS
        _intercept_r = _DEFENSE_INTERCEPT_RADIUS
        _visible = [a for a in offensive if a.is_alive()]
        for _idx, _d in enumerate(_unassigned):
            _nearest, _best = None, _intercept_r ** 2
            for _a in _visible:
                _d2 = ((_a.position[0] - _d.position[0]) ** 2 +
                       (_a.position[1] - _d.position[1]) ** 2)
                if _d2 < _best:
                    _best, _nearest = _d2, _a
            if traffic is not None:
                if _nearest is not None:
                    goal = _nearest.position
                else:
                    # Stable patrol slot even when neighbours change assignment.
                    if not hasattr(_d, "_patrol_angle"):
                        _d._patrol_angle = _idx * 2.399963
                    angle = _d._patrol_angle
                    goal = (base_position[0] + _patrol_r*math.cos(angle),
                            base_position[1] + _patrol_r*math.sin(angle), base_position[2]+30.)
                traffic.request(_d, goal, 1, target=_nearest)
            elif _nearest is not None:
                chase_target(_d, _nearest, map_grid=map_grid)
            else:
                _ang = _idx * 2.399963
                _px = float(base_position[0]) + _patrol_r * math.cos(_ang)
                _py = float(base_position[1]) + _patrol_r * math.sin(_ang)
                chase_point(_d, [_px, _py, float(base_position[2]) + 30.0],
                            map_grid=map_grid)


def update_path_followers(drones, sim_time):
    """每帧推进 CBS 路径；路径走完后回退到当前分配目标/悬停。"""
    for drone in drones:
        follower = getattr(drone, "_path_follower", None)
        if follower is None:
            continue
        if getattr(drone, "_assigned_target", None) is None:
            drone._path_follower = None
            drone._cbs_path = None
            drone._cbs_goal = None
            continue
        if follower.update(sim_time):
            continue
        drone._path_follower = None   # 路径走完/失效即清，回退追逐
        drone._cbs_path = None
        drone._cbs_goal = None
        target = getattr(drone, "_assigned_target", None)
        if target is not None and target.is_alive():
            chase_target(drone, target)
        else:
            drone.set_velocity([0.0, 0.0, 0.0])


#=================暂行无人机生成策略，之后要被任务分配算法替代============================================

def spawn_random_drone(config: dict, drones: list, base_position: list = None,
                       map_grid=None, swarm=None, sim_time=None) -> None:
    """生成一队普通机和独立的特殊机，关闭编队后沿用每批 2 至 4 架。"""
    if base_position is None:
        base_position = [0.0, 0.0, 0.0]

    offensive = [d for d in drones if _is_offensive(d) and d.is_alive()]
    sim_cfg = config.get("simulation", {})
    max_offensive = int(sim_cfg.get("max_offensive", 6))
    remaining_slots = max_offensive - len(offensive)
    if swarm is not None and swarm.wait_for_wave(remaining_slots, max_offensive, sim_time):
        return
    if remaining_slots <= 0:
        return

    grouped = swarm is not None and swarm.size > 1
    limit = 2*swarm.size if grouped else random.randint(2, 4)
    burst_count = min(limit, remaining_slots)
    ard_prob = float(config.get("simulation", {}).get("anti_radiation_spawn_prob", 0.15))

    def _random_border_position():
        """在地图边界内部随机生成一个位置（默认 ±460~490，可由 simulation.spawn_band 覆盖）。"""
        _alt = config.get("simulation", {}).get("spawn_altitude", [100.0, 250.0])
        z = random.uniform(float(_alt[0]), float(_alt[1]))
        _rect = config.get("simulation", {}).get("spawn_rect")
        if _rect:
            # S8b-4g：沿障碍 bbox 外 margin~2*margin 的带内出生
            xmin, xmax, ymin, ymax, margin = (float(v) for v in _rect)
            direction = random.choice(['top', 'bottom', 'left', 'right'])
            if direction == 'top':
                x, y = random.uniform(xmin, xmax), random.uniform(ymax + margin, ymax + 2 * margin)
            elif direction == 'bottom':
                x, y = random.uniform(xmin, xmax), random.uniform(ymin - 2 * margin, ymin - margin)
            elif direction == 'left':
                x, y = random.uniform(xmin - 2 * margin, xmin - margin), random.uniform(ymin, ymax)
            else:
                x, y = random.uniform(xmax + margin, xmax + 2 * margin), random.uniform(ymin, ymax)
        else:
            band = config.get("simulation", {}).get("spawn_band", [460.0, 490.0, 480.0])
            low, high, side = float(band[0]), float(band[1]), float(band[2])
            direction = random.choice(['top', 'bottom', 'left', 'right'])
            if direction == 'top':
                x, y = random.uniform(-side, side), random.uniform(low, high)
            elif direction == 'bottom':
                x, y = random.uniform(-side, side), random.uniform(-high, -low)
            elif direction == 'left':
                x, y = random.uniform(-high, -low), random.uniform(-side, side)
            else:
                x, y = random.uniform(low, high), random.uniform(-side, side)
        if map_grid is not None:
            try:
                roof = float(map_grid.get_max_height_at_world(x, y))
                z = max(z, roof + 10.0)
            except Exception:
                pass
        return [x, y, min(350.0, z)]

    members = []
    origin = None
    for _ in range(burst_count):
        if random.random() < ard_prob:
            position = _random_border_position()
            name = _make_drone_name("AntiRad")
            create_anti_radiation_drone(name, position, config, drones)
        else:
            drone_type = random.choice(["attack", "tank"])
            if origin is None or not grouped:
                origin = _random_border_position()
            position = list(origin)
            name = _make_drone_name(drone_type.capitalize())
            if drone_type == "attack":
                create_attack_drone(name, position, config, drones)
            elif drone_type == "tank":
                create_tank_drone(name, position, config, drones)
            if grouped:
                members.append(drones[-1])
                if len(members) == swarm.size:
                    break
    if len(members) >= 2:
        swarm.form(members, origin, base_position)

# ── S3：补员节流与比例采样（C1 + C3）──
_DEFENSE_TICK = 0
_DEFENSE_LAST_CHECK_FRAME = -10 ** 9
_DEFENSE_RATIO = 1.0


def _reset_defense_throttle() -> None:
    """重置补员节流状态（每局开始时调用）。"""
    global _DEFENSE_TICK, _DEFENSE_LAST_CHECK_FRAME, _DEFENSE_RATIO
    _DEFENSE_TICK = 0
    _DEFENSE_LAST_CHECK_FRAME = -10 ** 9
    _DEFENSE_RATIO = 1.0


def _sample_defender_ratio(config: dict) -> float:
    """C3：按 defense 段采样防守方/进攻方比例。

    70% 概率落在 [ratio_below_min, ratio_below_max]，否则落在
    [ratio_above_min, ratio_above_max]；无 defense 段时回退到
    simulation.defender_ratio（保持旧行为）。
    """
    cfg = config.get("defense", {}) or {}
    if not isinstance(cfg, dict) or not cfg:
        return float(config.get("simulation", {}).get("defender_ratio", 1.0))
    if random.random() < float(cfg.get("ratio_below_probability", 0.70)):
        lo, hi = (float(cfg.get("ratio_below_min", 0.45)),
                  float(cfg.get("ratio_below_max", 0.60)))
    else:
        lo, hi = (float(cfg.get("ratio_above_min", 0.60)),
                  float(cfg.get("ratio_above_max", 0.80)))
    if lo > hi:
        lo, hi = hi, lo
    return random.uniform(lo, hi)


def balance_defenders(config: dict, drones: list, base_positions: list | None = None,
                      map_grid=None) -> None:
    """基于进攻方数量补充防守方；新防守方从基地附近空地起飞，不再堆在原点。

    S3：每 `defense.replenish_interval` 秒才检查一次；每个检查点采样一次比例并缓存，
    单次补充不超过 `defense.max_spawn_per_tick`。
    """
    global _DEFENSE_TICK, _DEFENSE_LAST_CHECK_FRAME, _DEFENSE_RATIO
    _DEFENSE_TICK += 1
    def_cfg = config.get("defense", {}) or {}
    fps = float(config.get("simulation", {}).get("fps", 30) or 30) or 30.0
    gap = max(1, int(round(float(def_cfg.get("replenish_interval", 2.0)) * fps)))
    if _DEFENSE_TICK - _DEFENSE_LAST_CHECK_FRAME < gap:
        return
    _DEFENSE_LAST_CHECK_FRAME = _DEFENSE_TICK
    _DEFENSE_RATIO = _sample_defender_ratio(config)      # 每个 tick 只采样一次

    offensive = [d for d in drones if _is_offensive(d) and d.is_alive()]

    defenders_alive = [d for d in drones if not _is_offensive(d) and d.is_alive()]
    ratio = _DEFENSE_RATIO
    # S9b-3 修复：ARD 也是威胁，必须计入防守方编制（此前只按非 ARD 数量算）
    target_count = int(len(offensive) * ratio)
    need = max(0, target_count - len(defenders_alive))
    need = min(need, max(0, int(def_cfg.get("max_spawn_per_tick", 8))))
    if need <= 0:
        return

    fallback_base = config.get("base", {}).get("position", [0.0, 0.0, 0.0])
    bases = base_positions or [fallback_base]
    scout_p = _scout_probability()   # S6a：随雷达损毁率爬升

    def _free_spawn(base, slot: int = 0) -> list:
        # S9a：按黄金角铺开 + 40–60 m 环带，避免同批补员挤在一侧
        _base_angle = (len(defenders_alive) + slot) * 2.399963
        if map_grid is not None:
            for _ in range(24):
                angle = _base_angle + random.uniform(-0.35, 0.35)
                radius = random.uniform(40.0, 60.0)
                x = float(base[0]) + radius * math.cos(angle)
                y = float(base[1]) + radius * math.sin(angle)
                if not map_grid.is_occupied(x, y):
                    return [x, y, random.uniform(30.0, 80.0)]
            bgx, bgy = map_grid.world_to_grid(base[0], base[1])
            for _ in range(160):
                gx = bgx + random.randint(-15, 15)
                gy = bgy + random.randint(-15, 15)
                if not map_grid.is_grid_occupied(gx, gy):
                    x, y = map_grid.grid_to_world(gx, gy)
                    return [float(x), float(y), random.uniform(30.0, 80.0)]
            for _ in range(300):
                gx = random.randrange(map_grid.width)
                gy = random.randrange(map_grid.height)
                if not map_grid.is_grid_occupied(gx, gy):
                    x, y = map_grid.grid_to_world(gx, gy)
                    return [float(x), float(y), random.uniform(30.0, 80.0)]
        return [float(base[0]), float(base[1]), random.uniform(30.0, 80.0)]

    for _slot in range(need):
        base = random.choice(bases)
        drone_type = "scout" if random.random() < scout_p else "interceptor"
        position = _free_spawn(base, slot=_slot)
        name = _make_drone_name(drone_type.capitalize())
        if drone_type == "scout":
            create_scout_drone(name, position, config, drones)
        else:
            create_interceptor_drone(name, position, config, drones)
    LOGGER.info("Replenish t=%.1f ratio=%.2f need=%d",
                _DEFENSE_TICK / fps, ratio, need)


def _build_assignment_config(config: dict):
    """从主配置中构建任务分配配置，支持在 config.yaml 中直接调参。"""
    from algorithms.auction_assign import ImprovedAuctionConfig

    raw = config.get("assignment", {})
    if not isinstance(raw, dict):
        LOGGER.warning("Config key 'assignment' must be a mapping. Using defaults.")
        return ImprovedAuctionConfig()

    valid_keys = {item.name for item in fields(ImprovedAuctionConfig)}
    unknown_keys = sorted(set(raw.keys()) - valid_keys)
    if unknown_keys:
        LOGGER.warning("Unknown assignment config keys ignored: %s", ", ".join(unknown_keys))

    kwargs = {key: raw[key] for key in valid_keys if key in raw}
    try:
        return ImprovedAuctionConfig(**kwargs)
    except (TypeError, ValueError) as exc:
        LOGGER.warning("Invalid assignment config detected, using defaults: %s", exc)
        return ImprovedAuctionConfig()

#==================================================================================================


# ======================================================================
# 无人机数量峰值统计
# ======================================================================
_EMPTY_PEAK = {
    "max_total": 0,            # 单帧最大总架数（存活+坠毁中）
    "max_alive_total": 0,      # 单帧最大存活总架数
    "time_max_total": 0.0,     # 达到 max_total 时的仿真时间
    "time_max_alive": 0.0,     # 达到 max_alive_total 时的仿真时间
    "breakdown_total": {},     # max_total 时的细分：{类型: 数量}
    "breakdown_alive": {},     # max_alive_total 时的细分：{类型: 数量}
    "offensive_max": 0,        # max_alive_total 时进攻方存活数
    "defensive_max": 0,        # max_alive_total 时防守方存活数
    "total_frames": 0,         # 总帧数
}


_DRONE_COUNT_PEAK = _EMPTY_PEAK.copy()


def _update_drone_count_peak(drones: list, sim_elapsed: float) -> None:
    """每帧调用，更新无人机数量峰值统计。

    统计两个维度：
    1. 总架数（含存活 + 已坠毁但未清除的无人机）= len(drones)
    2. 存活架数（仅存活）

    Args:
        drones: 当前帧的全部无人机列表。
        sim_elapsed: 仿真已运行时间（秒）。
    """
    global _DRONE_COUNT_PEAK
    _DRONE_COUNT_PEAK["total_frames"] += 1

    # 按类型细分（所有无人机，含坠毁中）
    type_counts_total = {}
    for d in drones:
        t = d.drone_type
        type_counts_total[t] = type_counts_total.get(t, 0) + 1
    total = len(drones)

    # 按类型细分（仅存活）
    alive = [d for d in drones if d.is_alive()]
    type_counts_alive = {}
    for d in alive:
        t = d.drone_type
        type_counts_alive[t] = type_counts_alive.get(t, 0) + 1
    alive_total = len(alive)

    # 更新总架数峰值
    if total > _DRONE_COUNT_PEAK["max_total"]:
        _DRONE_COUNT_PEAK["max_total"] = total
        _DRONE_COUNT_PEAK["time_max_total"] = sim_elapsed
        _DRONE_COUNT_PEAK["breakdown_total"] = dict(type_counts_total)

    # 更新存活架数峰值
    if alive_total > _DRONE_COUNT_PEAK["max_alive_total"]:
        _DRONE_COUNT_PEAK["max_alive_total"] = alive_total
        _DRONE_COUNT_PEAK["time_max_alive"] = sim_elapsed
        _DRONE_COUNT_PEAK["breakdown_alive"] = dict(type_counts_alive)
        _DRONE_COUNT_PEAK["offensive_max"] = sum(
            1 for d in alive if is_offensive_type(d.drone_type)
        )
        _DRONE_COUNT_PEAK["defensive_max"] = alive_total - _DRONE_COUNT_PEAK["offensive_max"]


def _print_drone_count_report() -> None:
    """仿真结束后打印无人机数量峰值报告。"""
    p = _DRONE_COUNT_PEAK
    print("\n" + "=" * 60)
    print("  无人机数量峰值统计报告 (Drone Count Peak Report)")
    print("=" * 60)

    # ---- 总架数峰值 ----
    print(f"\n[1] 单帧最大总架数（含坠毁中）: {p['max_total']}")
    print(f"    发生时间: {p['time_max_total']:.1f}s / 仿真帧数: {p['total_frames']}")
    if p["breakdown_total"]:
        print(f"    细分: {_format_breakdown(p['breakdown_total'])}")

    # ---- 存活架数峰值 ----
    print(f"\n[2] 单帧最大存活架数: {p['max_alive_total']}")
    print(f"    发生时间: {p['time_max_alive']:.1f}s")
    print(f"    进攻方存活: {p['offensive_max']}  |  防守方存活: {p['defensive_max']}")
    if p["breakdown_alive"]:
        print(f"    细分: {_format_breakdown(p['breakdown_alive'])}")

    print("\n" + "=" * 60)


def _format_breakdown(breakdown: dict) -> str:
    """格式化机型细分字典。

    Args:
        breakdown: {机型名: 数量} 字典。

    Returns:
        形如 "AttackDrone=26, TankDrone=37" 的字符串。
    """
    known = ["AttackDrone", "TankDrone", "AntiRadiationDrone",
             "ScoutDrone", "InterceptorDrone"]
    parts = [f"{t}={breakdown[t]}" for t in known if t in breakdown]
    # 兜底：未知类型
    parts.extend(f"{t}={c}" for t, c in breakdown.items() if t not in known)
    return ", ".join(parts)


def _prepare_map(name):
    """Load CPU assets before replacing the active round. Never touch the renderer here."""
    from utils.background_loader import load_background
    root = Path(__file__).resolve().parent
    config = load_config(root / "config.yaml", scene=name)
    asset = root / config["visual"]["background_asset"]
    if not asset.is_file():
        raise FileNotFoundError(asset)
    background = load_background(config)
    if background.grid is None or abs(float(background.mesh.get_min_bound()[2])) > .5:
        raise ValueError("Invalid map geometry")
    return config, background


def _poll_map_change(display):
    """Keep the current view responsive while loading. Failed loads leave it intact."""
    from concurrent.futures import ThreadPoolExecutor
    name = display.requested_map
    try:
        with ThreadPoolExecutor(max_workers=1) as worker:
            future = worker.submit(_prepare_map, name)
            while not future.done():
                if not display.app.run_one_tick():
                    display.is_open = False
                    return None
                display.process_commands()
                if not display.is_open:
                    return None
                time.sleep(.016)
            return future.result()
    except Exception:
        LOGGER.exception("Unable to switch map to %s", name)
        display.map_failed()
        return None


def run_simulation(config: dict, *, headless=False, seed=None, seconds=None):
    """Run one evaluation or successive GUI rounds without changing the input config."""
    from copy import deepcopy

    display = None
    config = deepcopy(config)
    while True:
        if seed is not None:
            import numpy as np
            random.seed(seed)
            np.random.seed(seed)
        if headless:
            config["simulation"]["headless"] = True
        if seconds is not None:
            config["simulation"]["duration"] = seconds
        result, switch = _run_round(config, display)
        if switch is None:
            return result
        display, config, background = switch
        try:
            display.replace_map(config, background)
        except Exception:
            display.close_window()
            raise


def _run_round(config, display):
    _DRONE_COUNT_PEAK.update(_EMPTY_PEAK)
    switch = None
    _reset_drone_name_seq()
    _reset_assignment_throttle()
    _reset_cbs_throttle()
    _reset_defense_throttle()
    update_chase_strategy._last_cbs_time = -1e9
    update_chase_strategy._last_cbs_paths = None
    update_chase_strategy._last_cbs_signature = None
    global _ASSIGNMENT_CONFIG
    _ASSIGNMENT_CONFIG = _build_assignment_config(config)
    sim_cfg = config.get("simulation", {})
    global _OFFENSIVE_AVOID_SETTINGS
    _OFFENSIVE_AVOID_SETTINGS = {
        "enabled": bool(sim_cfg.get("offensive_obstacle_avoid", True)),
        "low_altitude_threshold": float(sim_cfg.get("offensive_avoid_low_alt_threshold", 30.0)),
        "corridor_cells": int(sim_cfg.get("offensive_avoid_corridor_cells", 1)),
        "sample_count": int(sim_cfg.get("offensive_avoid_sample_count", 8)),
    }

    _KILL_STATS["attacker"] = 0
    _KILL_STATS["defender"] = 0
    _AVOID_STATS["blocked"] = 0
    _AVOID_STATS["detour"] = 0
    _AVOID_STATS["climb"] = 0
    drones = []
    #创建无人机初始团队
    base_manager = BaseManager(config)
    #创建基地管理器实例, 从配置中读取基地的相关参数
    # 雷达传感器已移除，仿真不再执行探测扫描
    _vis_cfg = config.get("visual", {}) or {}
    enable_trails = bool(_vis_cfg.get("enable_trails", sim_cfg.get("enable_trails", False)))
    if display is None and Open3DDisplay is not None and not sim_cfg.get("headless"):
        try:
            _dashed = bool((config.get("visual", {}) or {}).get("enable_dashed_lines", True))
            display = Open3DDisplay(map_size=(config["map"]["width"], config["map"]["height"]),
                                    obj_model_path=None, enable_trails=enable_trails, enable_dashed_lines=_dashed)
            if hasattr(display, "set_config"):
                display.set_config(config)   # S8b-4d：让 display 用合并后的配置
            display.open_window()
            display._init_map_data()
        except Exception:
            LOGGER.exception("Open3D initialization failed; running headless")
            if display is not None:
                display.close_window()
            display = None

    # Load each map once. Geometry, layout and elevation must use the same asset.
    _bg_obj = getattr(display, "background", None)
    active_grid = getattr(display, "map_grid", None)
    if active_grid is None:
        from utils.background_loader import load_background
        _bg_obj = load_background(config)
        active_grid = _bg_obj.grid
        if active_grid is None:
            raise RuntimeError("Map grid unavailable, check visual.background_asset")
    _surface = getattr(_bg_obj, "surface", None)
    # 旧二维模式在地形场景停用。高度场模式始终使用 active_grid 和地表。
    layout_grid = getattr(_bg_obj, "layout_grid", None) or active_grid
    _move_grid = None if _surface is not None else layout_grid
    _gmode = str((config.get("visual", {}) or {}).get("ground_mode", "plane") or "plane").lower()
    if _gmode != "plane" and _bg_obj is not None and getattr(_bg_obj, "has_ground", False):
        config.setdefault("visual", {})["ground_z"] = float(_bg_obj.ground_z)
    _apply_scene_scale(config, layout_grid, base_manager, surface=_surface)
    # S9b：非 plane 场景把基地/雷达抬到 ground_z（city 这类未启用 scale_auto 的场景）
    _gz_cfg = float((config.get("visual", {}) or {}).get("ground_z") or 0.0)
    if _gmode != "plane" and _gz_cfg > 0.0:
        _bp = list((config.get("base") or {}).get("position", [0.0, 0.0, 0.0]))
        if abs(float(_bp[2]) - _gz_cfg) > 1e-6:
            _bp[2] = _gz_cfg
            config.setdefault("base", {})["position"] = _bp
            if base_manager is not None:
                base_manager.position = list(_bp)

    fps = config["simulation"]["fps"]
    frame_time = 1.0 / fps
    duration = config["simulation"]["duration"]
    # S4.5：仿真时间 = 帧号 / fps（不再用墙钟），同 seed 才可复现
    total_frames = int(round(duration * fps)) if duration and duration > 0 else None
    frame_idx = 0
    plan_speed = float(config.get("path_planning", {}).get("plan_speed", 30.0))
    _ground_z = float((config.get("visual", {}) or {}).get("ground_z") or 0.0)
    min_flight_altitude = _ground_z + float(config.get("simulation", {}).get("min_flight_altitude", 5.0))
    traffic = None
    swarm = None
    nav_cfg = config.get("path_planning", {})
    if nav_cfg.get("height_aware", True):
        from algorithms.airspace import Airspace
        from algorithms.traffic import Traffic
        space = Airspace.for_fleet(active_grid, _surface, min_flight_altitude, nav_cfg)
        traffic = Traffic(space, frame_time, nav_cfg)
        swarm = SwarmController(config, space)
    if _ground_z > 0:
        LOGGER.info("[Ground] ground_z=%.2f min_flight_altitude=%.2f", _ground_z, min_flight_altitude)
    # 生成间隔支持从配置读取，便于做小规模仿真
    spawn_min = config.get("simulation", {}).get("spawn_interval_min", 1.0)
    spawn_max = config.get("simulation", {}).get("spawn_interval_max", 3.0)
    next_spawn_time = random.uniform(spawn_min, spawn_max)
    spawn_timer = 0.0
    # 反辐射无人机自毁检查间隔（每 0.5 秒集中检查一次）
    ard_check_interval = 0.5
    ard_check_timer = 0.0
    base_position = config["base"]["position"]   # 例如 [0, 0, 0]
    global _SCOUT_DETECT_RADIUS, _SCOUT_RATIO_WHEN_ALL_DOWN
    _def_cfg = config.get("defense", {}) or {}
    _SCOUT_DETECT_RADIUS = float(_def_cfg.get("scout_detect_radius", 500.0))
    _SCOUT_RATIO_WHEN_ALL_DOWN = float(_def_cfg.get("scout_ratio_when_all_radars_down", 0.20))
    global _DEFENSE_PATROL_RADIUS, _DEFENSE_INTERCEPT_RADIUS
    _DEFENSE_PATROL_RADIUS = float(_def_cfg.get("patrol_radius", 120.0) or 120.0)
    _DEFENSE_INTERCEPT_RADIUS = float(_def_cfg.get("local_intercept_radius", 250.0) or 250.0)
    # S5a：display 就绪后部署雷达（headless 时 map_grid=None）
    init_radars(config, map_grid=layout_grid,
                base_position=base_position, surface=_surface)
    if _surface is None:
        for _r in get_radars():   # S8b-4j：无地形时雷达抬到街道面
            _r.position[2] = float(base_position[2])
    if display is not None and hasattr(display, "set_radars"): display.set_radars(get_radars(), render=bool((config.get("radar") or {}).get("render", True)))

    if display is not None and getattr(display, "paused", False):
        # Paused map switches still need one draw to show the new base and terrain.
        display.update(drones, [], base_manager.get_health(), base_position)

    frame_costs = [] if sim_cfg.get("headless") and total_frames else None
    frame_start = time.perf_counter()
    try:
        while (total_frames is None or frame_idx < total_frames) and not base_manager.is_destroyed():
            if display is not None and not getattr(display, "is_open", True):
                break
            if display is not None and getattr(display, "requested_map", None):
                prepared = _poll_map_change(display)
                if not display.is_open:
                    break
                if prepared is not None:
                    switch = (display, *prepared)
                    break
                frame_start = time.perf_counter()
            # S7c：暂停时帧号/sim_elapsed 不前进，只跑 GUI 事件循环
            if display is not None and getattr(display, "paused", False):
                if not display.app.run_one_tick():
                    display.is_open = False
                    break
                if hasattr(display, "process_commands"):
                    display.process_commands()   # 暂停时命令仍可执行（S7d）
                    if not display.is_open:
                        break
                time.sleep(min(frame_time, .01))
                frame_start = time.perf_counter()
                continue
            frame_idx += 1
            sim_elapsed = frame_idx / fps
            # 当 duration<=0 时表示无限运行，否则按配置时长运行, 同时如果基地被摧毁了也要结束仿真

            #1.碰撞检测与处理
            collisions = detect_collisions(
                drones,
                min_distance=float(config.get("simulation", {}).get("collision_min_distance", 8.0)),
            )  # 收集这一帧中发生碰撞的无人机的列表"""
            if collisions:
                resolve_collisions(collisions)  #如果在这一帧中发生了碰撞, 那么对发生碰撞的无人机对执行resolve_collisions中的碰撞处理函数"""

            #2. 更新每架无人机的电量, 如果电量耗尽则触发坠毁流程
            for drone in drones:
                drone.update_battery(frame_time)

            #3. 更新坠毁无人机的状态
            for drone in drones:
                if drone.destroyed:  #如果无人机被判定摧毁
                    drone._path_follower = None   # 死亡即清，避免陈旧 follower 残留
                    drone._cbs_path = None
                    drone._cbs_goal = None
                    if not getattr(drone, "_kill_counted", False):
                        drone._kill_counted = True
                        _KILL_STATS["attacker" if is_offensive_type(drone.drone_type) else "defender"] += 1
                    if drone.falling:   #如果无人机还在"falling"的过程中
                        drone.update_fall(frame_time)   #更新它的falling状态
                    elif drone.impact:  #如果无人机已经落地
                        drone.update_death_timer(frame_time)    #更新death_timer(播放爆炸动画)

            #4.剔除爆炸结束的无人机，将其从整个仿真中清除
            drones = [d for d in drones if not d.should_remove()]
            #剔除drones列表中所有被 .should_move函数判断为"应该被移除"的无人机, 即更新drone列表"""

            #5.获取存活无人机列表
            alive_drones = [d for d in drones if not d.destroyed]

            # ---- 记录无人机数量峰值 ----
            _update_drone_count_peak(drones, sim_elapsed)

            #5.5 ARD 的雷达撞击判定已并入 update_chase_strategy 的进攻方循环

            #6. 更新存活无人机的追逐策略
            # 将 display.map_grid 传入路径规划模块；若 display 不存在则传入 None
            update_chase_strategy(
                alive_drones,
                base_position,
                _ASSIGNMENT_CONFIG,
                map_grid=_move_grid,
                base_position=base_position,
                sim_time=sim_elapsed,
                plan_speed=plan_speed,
                traffic=traffic,
                swarm=swarm,
            ) #进攻方的目标点暂时设定为基地位置
            if traffic is not None:
                traffic.step(sim_elapsed)
            else:
                update_path_followers(alive_drones, sim_elapsed)

            # 更新每架无人机的追逐策略 """

            #7. 更新存活无人机的位置
            #7.0 S8b-6a-1：移动前先抬到地表以上，避免 move_drone 把机体按到台地内部
            if traffic is None and _surface is not None and getattr(_surface, "valid", False):
                for drone in alive_drones:
                    try:
                        floor_z = float(_surface.height_at(drone.position[0], drone.position[1])) + 5.0
                        if float(drone.position[2]) < floor_z:
                            drone.position[2] = floor_z
                    except Exception:
                        pass
            for drone in alive_drones:
                if traffic is not None:
                    traffic.advance(drone, frame_time)
                    continue
                move_drone(
                    drone,
                    frame_time,
                    map_grid=_move_grid,
                    min_altitude=min_flight_altitude,
                )
            #对在alive_drone列表中(也就是确认存活的)无人机, 执行位置更新操作"""

            # 结束帧也要提交给窗口和回放，保留最终血量及爆炸。
            ended = base_manager.check_collisions(drones)
            if ended:
                LOGGER.info("Base destroyed! Attackers win!")
            else:
                #9. 随机生成进攻无人机
                existing = len(drones)
                spawn_timer += frame_time  #随机生成进攻方无人机
                if spawn_timer >= next_spawn_time:
                    spawn_timer = 0.0
                    next_spawn_time = random.uniform(spawn_min, spawn_max)
                    spawn_random_drone(
                        config, drones, base_position,
                        map_grid=layout_grid, swarm=swarm, sim_time=sim_elapsed,
                    )
                    if swarm is not None and swarm.size > 1:
                        # Preserve the old mean spawn rate (three aircraft per interval).
                        next_spawn_time *= max(1., (len(drones)-existing)/3.)

                #10. 平衡防守方数量
                balance_defenders(
                    config, drones,
                    base_positions=[base_position],
                    map_grid=layout_grid,
                )

                if swarm is not None and swarm.barrier and len(drones) > existing:
                    swarm.deploy([d for d in drones if d.is_alive() and not _is_offensive(d)],
                                 drones[existing:], base_position)
                if traffic is not None and len(drones) > existing:
                    traffic.place_new(drones[:existing], drones[existing:], _is_offensive)
                # Only legacy flight needs the coarse terrain clamp.
                if traffic is None and _surface is not None and getattr(_surface, "valid", False):
                    for drone in drones:          # 用 drones（含本帧新生成的），避免漏钳
                        if drone.destroyed:
                            continue
                        try:
                            floor_z = float(_surface.height_at(drone.position[0], drone.position[1])) + 5.0
                            if float(drone.position[2]) < floor_z:
                                drone.position[2] = floor_z
                        except Exception:
                            pass

            if frame_costs is not None:
                frame_costs.append(1000 * (time.perf_counter() - frame_start))
            if display is not None:
                try:
                    display.navigation_stats = traffic.stats() if traffic is not None else {}
                    display.update(drones, [], base_manager.get_health(), base_position)
                    if not display.is_open:
                        LOGGER.info("Visualization window closed, ending simulation.")
                        break
                    # Run GUI event loop tick
                    if not display.app.run_one_tick():
                        LOGGER.info("GUI event loop ended.")
                        display.is_open = False   # 防止 finally 对已关窗口再 close（D-021）
                        break
                except Exception:
                    LOGGER.exception("Display update failed; switching to headless")
                    try:
                        display.close_window()
                    except Exception:
                        LOGGER.exception("Open3D shutdown failed")
                    display = None
                    time.sleep(frame_time)
                    continue
            if ended:
                break
            elapsed = time.perf_counter() - frame_start
            if display is not None and elapsed < frame_time:
                time.sleep(frame_time - elapsed)   # GUI 保 30 fps；headless 全速
            frame_start = time.perf_counter()

        # A completed GUI round stays available for inspection and map selection.
        # Command-line evaluation and non-interactive displays still return directly.
        if (switch is None and display is not None and display.is_open
                and hasattr(display, "round_finished")):
            display.round_finished()
            while display.is_open:
                if display.requested_map:
                    prepared = _poll_map_change(display)
                    if prepared is not None:
                        switch = (display, *prepared)
                        break
                    if not display.is_open:
                        break
                if not display.app.run_one_tick():
                    display.is_open = False
                    break
                display.process_commands()
                time.sleep(.01)
    finally:
        if traffic is not None:
            LOGGER.info("[Navigation] %s", traffic.stats())
        LOGGER.info("[Avoid] blocked=%d detour=%d climb=%d",
                    _AVOID_STATS["blocked"], _AVOID_STATS["detour"], _AVOID_STATS["climb"])
        _print_drone_count_report()
        sys.stdout.flush()
        if switch is None and display is not None and hasattr(display, "window"):
            display.close_window()
            sys.stdout.flush()
            if os.name != "nt":
                os._exit(0)   # Linux: avoid Filament teardown (D-021/S7e)

    metrics = {}
    if frame_costs:
        import numpy as np
        metrics["frame_ms"] = {f"p{q}": round(float(v), 4) for q, v in
                               zip((50, 95, 99), np.percentile(frame_costs, (50, 95, 99)))}
    return {
        **metrics,
        "scene": (config.get("scene") or {}).get("name", "city"),
        "navigation": traffic.stats() if traffic is not None else {},
        "peak_alive": _DRONE_COUNT_PEAK["max_alive_total"],
        "base_health": float(base_manager.health),
        "base_destroyed": bool(base_manager.is_destroyed()),
        "base_hits": int(getattr(base_manager, "hit_count", 0)),
        "frames": int(frame_idx),
        "sim_seconds": round(frame_idx / fps, 2),
        "attackers_killed": _KILL_STATS["attacker"],
        "defenders_killed": _KILL_STATS["defender"],
        "radars": [{"name": r.name, "health": float(r.health),
                    "destroyed": bool(r.destroyed), "hits": int(r.hit_count)}
                   for r in get_radars()],
    }, switch


def cli(argv=None):
    """Start a visual session or measure one complete, unpaced simulation."""
    import argparse
    import json

    parser = argparse.ArgumentParser(description="AirCombat 三维集群仿真")
    parser.add_argument("--scene", choices=("city", "ruined", "coast"), help="启动地图")
    parser.add_argument("--seed", type=int, help="随机种子，每次重开时重新应用")
    parser.add_argument("--seconds", type=float, help="每局仿真秒数，默认读取配置")
    parser.add_argument("--headless", action="store_true", help="无窗口运行一局，不限制播放速度")
    parser.add_argument("--report", type=Path, help="保存本局 JSON 报告，配合 --headless 使用")
    args = parser.parse_args(argv)
    if args.seed is not None and not 0 <= args.seed < 2**32:
        parser.error("--seed 须为 0 至 4294967295 之间的整数")
    if args.report and not args.headless:
        parser.error("--report 需要 --headless")
    if OPEN3D_IMPORT_ERROR is not None and not args.headless:
        parser.error(f"无法加载图形界面，请按 README 安装依赖。{OPEN3D_IMPORT_ERROR}")
    config = load_config(Path(__file__).resolve().with_name("config.yaml"), scene=args.scene)
    if args.seconds is not None:
        frames = args.seconds * config["simulation"]["fps"]
        if not math.isfinite(frames) or round(frames) < 1:
            parser.error("--seconds 须为正数且至少可运行一帧")
    LOGGER.info("Starting AirCombat simulation")
    result = run_simulation(config, headless=args.headless, seed=args.seed, seconds=args.seconds)
    if args.headless:
        report = json.dumps({**result, "seed": args.seed}, ensure_ascii=False, indent=2)
        if args.report:
            args.report.parent.mkdir(parents=True, exist_ok=True)
            args.report.write_text(report + "\n", encoding="utf-8")
            LOGGER.info("Report saved to %s", args.report.resolve())
        else:
            print(report)
    LOGGER.info("Simulation ended")


if __name__ == "__main__":
    cli()
