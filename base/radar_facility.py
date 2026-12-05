"""地面雷达设施。

新场景要素（2026-10-31 引入）：
- 地图上固定部署 2 座地面雷达（红色三角锥），不落在建筑物上；
- 雷达可探测 `detect_radius` 内的进攻方，并把目标信息广播给防守方；
- 雷达存活期间不生成侦察机（由雷达提供全部态势感知）；
- 雷达被反辐射无人机（现改为"雷达攻击机"）撞击后损毁；
- 雷达全部损毁后，雷达攻击机退化为普通攻击机（目标改为基地）。

该模块不依赖 Open3D，可安全用于无头评估。
"""

from __future__ import annotations

import math
import random
from typing import Iterable, List, Optional, Sequence


class RadarFacility:
    """一座地面雷达设施。"""

    def __init__(self, name: str, position: Sequence[float],
                 health: float = 200.0, detect_radius: float = 5000.0) -> None:
        self.name = name
        self.position: List[float] = [float(position[0]), float(position[1]), 0.0]
        self.max_health = float(health)
        self.health = float(health)
        self.detect_radius = float(detect_radius)
        self.drone_type = "RadarFacility"
        self.size = 8.0            # 三角锥底边半径（米），仅供显示
        self.destroyed = False
        # 累计被撞击次数（评估器用它度量"漏到雷达的进攻方数量"）
        self.hit_count = 0

    # ── 状态 ──
    def is_alive(self) -> bool:
        return (not self.destroyed) and self.health > 0.0

    def take_damage(self, damage: float) -> bool:
        """扣血，返回 True 表示本次攻击导致雷达被摧毁。"""
        if not self.is_alive():
            return False
        self.health -= float(damage)
        self.hit_count += 1
        if self.health <= 0.0:
            self.health = 0.0
            self.destroyed = True
            return True
        return False

    # ── 探测 ──
    def covers(self, position: Sequence[float]) -> bool:
        """该位置是否在本雷达的探测半径内。"""
        dx = float(position[0]) - self.position[0]
        dy = float(position[1]) - self.position[1]
        return dx * dx + dy * dy <= self.detect_radius ** 2

    def __repr__(self) -> str:  # pragma: no cover - 调试用
        return (f"RadarFacility(name={self.name!r}, pos={self.position}, "
                f"hp={self.health:.0f}/{self.max_health:.0f})")


def alive_radars(radars: Iterable[RadarFacility]) -> List[RadarFacility]:
    """过滤出仍然存活的雷达。"""
    return [r for r in radars if r.is_alive()]


def _is_free_ground(x: float, y: float, map_grid) -> bool:
    """该点是否是可放雷达的地面（不压建筑物、且在地图范围内）。"""
    if map_grid is None:
        return True
    try:
        gx, gy = map_grid.world_to_grid(x, y)
        if not (0 <= gx < map_grid.width and 0 <= gy < map_grid.height):
            return False
        return not map_grid.is_grid_occupied(gx, gy)
    except Exception:
        return True


def build_radars(config: dict, base_position: Sequence[float],
                 map_grid=None, surface=None, water_level: float = 0.0) -> List[RadarFacility]:
    """按配置生成雷达，尽量拉开间距以覆盖整张地图。

    选点策略（最远点采样 / farthest-point sampling，确定性）：
    1. 在"距基地 base_distance_min~base_distance_max、不压建筑物"的可行域里
       随机撒 `candidate_samples` 个候选点（消耗全局 random，评估器中已按种子播种）；
    2. 第 1 座取**离基地最远**的候选（尽量往外铺）；
    3. 之后每一座取"离已选雷达最近距离最大"的候选（最远点采样），
       且与已选雷达的间距不低于 `min_separation`；
    4. 若凑不够，退化为放宽 min_separation 再选；仍不够则用固定偏移兜底。

    Args:
        config: 主配置（读取 ``radar`` 段）。
        base_position: 基地坐标。
        map_grid: 可选地图网格，用于避开建筑物。

    Returns:
        List[RadarFacility]: 雷达列表。
    """
    cfg = (config.get("radar") or {})
    count = max(1, int(cfg.get("count", 2)))
    health = float(cfg.get("health", 200.0))
    detect_radius = float(cfg.get("detect_radius", 700.0))
    d_min = float(cfg.get("base_distance_min", 150.0))
    d_max = float(cfg.get("base_distance_max", 450.0))
    min_sep = float(cfg.get("min_separation", 400.0))
    n_samples = int(cfg.get("candidate_samples", 600))
    # D-009：用独立 RNG，避免 600 次采样平移仿真随机流
    rng = random.Random(int(cfg.get("placement_seed", 20261203)))

    bx, by = float(base_position[0]), float(base_position[1])

    # ── 1. 采样可行候选点 ──
    import numpy as _np
    up_thr = math.cos(math.radians(30.0))

    def _surface_ok(x, y):
        if surface is None or not getattr(surface, "valid", False):
            return True, 0.0
        try:
            h = float(surface.height_at(x, y))
            nu = float(surface.normal_up_at(x, y))
            ok = (h > water_level + 2.0 and nu >= up_thr)
            if ok and hasattr(surface, "min_z"):
                _c = surface._cell(x, y)
                # S9b-3 修复：整格都要在水面以上，且格内高差小（悬崖/水边会让锥体悬空）
                ok = (_c is not None
                      and float(surface.min_z[_c]) > water_level + 2.0
                      and float(surface.range_at(x, y)) <= 4.0)
                if ok:
                    h = 0.5 * (h + float(surface.min_z[_c]))
            return ok, h
        except Exception:
            return False, 0.0

    candidates: List[List[float]] = []
    for _ in range(max(50, n_samples)):
        ang = rng.uniform(0.0, 2.0 * math.pi)
        dist = rng.uniform(d_min, d_max)
        x = bx + dist * math.cos(ang)
        y = by + dist * math.sin(ang)
        if not _is_free_ground(x, y, map_grid):
            continue
        ok, h = _surface_ok(x, y)
        if ok:
            candidates.append([x, y, float(h)])
    if not candidates:
        candidates = [[bx + 120.0 * (i + 1), by, 0.0] for i in range(count)]

    def _d2(a, b) -> float:
        return (a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2

    chosen: List[List[float]] = []

    # ── 2. 第一座：离基地最远 ──
    chosen.append(max(candidates, key=lambda c: _d2(c, (bx, by, 0.0))))

    # ── 3. 其余：最远点采样，先要求 min_sep，不够再放宽 ──
    for _relax in (1.0, 0.75, 0.5, 0.25):
        while len(chosen) < count:
            pool = [c for c in candidates
                    if all(_d2(c, o) >= (min_sep * _relax) ** 2 for o in chosen)]
            if not pool:
                break
            chosen.append(max(pool, key=lambda c: min(_d2(c, o) for o in chosen)))
        if len(chosen) >= count:
            break

    # ── 4. 兜底 ──
    while len(chosen) < count:
        chosen.append([bx + 120.0 * (len(chosen) + 1), by, 0.0])

    radars = []
    for i, pos in enumerate(chosen[:count]):
        r = RadarFacility(f"Radar-{i + 1}", pos, health=health,
                          detect_radius=detect_radius)
        r.position[2] = float(pos[2])   # S8b-6a：雷达站在地表高度上
        radars.append(r)
    return radars


def pick_radar_target(radars: Iterable[RadarFacility],
                      from_position: Optional[Sequence[float]] = None
                      ) -> Optional[RadarFacility]:
    """为雷达攻击机挑选目标：优先离自己最近的存活雷达。"""
    alive = alive_radars(radars)
    if not alive:
        return None
    if from_position is None:
        return alive[0]   # D-009：不再碰全局 random
    fx, fy = float(from_position[0]), float(from_position[1])
    return min(alive, key=lambda r: (r.position[0] - fx) ** 2 + (r.position[1] - fy) ** 2)
