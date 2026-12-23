"""背景资源加载（S8-0）：legacy（TriangleMesh）与 model（TriangleModel）双后端。

后端由 `visual.background_backend` 选择（默认 legacy），资源由
`visual.background_asset` 指定。两者最终都得到：
  - 归一化后的 mesh（用于体素化/包围盒）
  - MapGrid（障碍网格）
  - 可选 TriangleModel（供 Open3DScene.add_model 保留材质）
  - 4x4 归一化变换 T

模块级缓存避免 display 与 headless 在同一进程内重复加载。
"""

from __future__ import annotations

import logging
import os
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Optional

import numpy as np
import open3d as o3d

from utils.map_grid import MapGrid
from utils.obj_voxelizer import normalize_mesh, rasterize_roofs, voxelize_mesh

REPO = Path(__file__).resolve().parents[1]
DEFAULT_ASSET = "Data/maps/3d66.com_JJI54558918189.obj"

LOGGER = logging.getLogger(__name__)

_CACHE: dict = {}


class TerrainSurface:
    """S8b-6a：模型地形的 20 m 高度/朝向栅格。"""

    def __init__(self, min_x, min_y, cell, max_z, normal_up, min_z=None):
        self.min_x = float(min_x)
        self.min_y = float(min_y)
        self.cell = float(cell)
        self.max_z = max_z
        self.normal_up = normal_up
        self.min_z = min_z if min_z is not None else max_z
        self.w, self.h = max_z.shape   # 行=x 格，列=y 格

    @property
    def valid(self) -> bool:
        return self.h > 0 and self.w > 0 and float(self.max_z.max()) > 0.0

    def _cell(self, x, y):
        gx = int((float(x) - self.min_x) / self.cell)
        gy = int((float(y) - self.min_y) / self.cell)
        if 0 <= gx < self.w and 0 <= gy < self.h:
            return gx, gy
        return None

    def height_at(self, x, y, default=0.0) -> float:
        c = self._cell(x, y)
        return float(self.max_z[c]) if c is not None else float(default)

    def normal_up_at(self, x, y, default=0.0) -> float:
        c = self._cell(x, y)
        return float(self.normal_up[c]) if c is not None else float(default)

    def range_at(self, x, y, default=1e9) -> float:
        """S9b-3 修复：格内高差（max_z - min_z），用于只选"平整地面"。"""
        c = self._cell(x, y)
        if c is None:
            return float(default)
        return float(self.max_z[c]) - float(self.min_z[c])


def _build_surface(mesh, cell: float = 20.0):
    """从 mesh 三角形建 20 m 地形栅格：每格取 max_z 与最大 up 法线分量。"""
    try:
        verts = np.asarray(mesh.vertices)
        tris = np.asarray(mesh.triangles)
        if len(verts) == 0 or len(tris) == 0:
            return None
        v0, v1, v2 = verts[tris[:, 0]], verts[tris[:, 1]], verts[tris[:, 2]]
        cross = np.cross(v1 - v0, v2 - v0)
        norm = np.linalg.norm(cross, axis=1)
        nz = np.abs(cross[:, 2]) / np.maximum(norm, 1e-9)
        zmax = np.maximum.reduce([v0[:, 2], v1[:, 2], v2[:, 2]])
        zmin = np.minimum.reduce([v0[:, 2], v1[:, 2], v2[:, 2]])
        cx = (v0[:, 0] + v1[:, 0] + v2[:, 0]) / 3.0
        cy = (v0[:, 1] + v1[:, 1] + v2[:, 1]) / 3.0
        min_x, min_y = float(cx.min()), float(cy.min())
        w = int((cx.max() - min_x) / cell) + 1
        h = int((cy.max() - min_y) / cell) + 1
        max_z = np.zeros((w, h), dtype=float)
        normal_up = np.zeros((w, h), dtype=float)
        min_z = np.full((w, h), np.inf, dtype=float)
        gx = ((cx - min_x) / cell).astype(int)
        gy = ((cy - min_y) / cell).astype(int)
        np.maximum.at(max_z, (gx, gy), zmax)
        np.minimum.at(min_z, (gx, gy), zmin)
        np.maximum.at(normal_up, (gx, gy), nz)
        min_z[~np.isfinite(min_z)] = 0.0
        return TerrainSurface(min_x, min_y, cell, max_z, normal_up, min_z)
    except Exception:
        return None


@dataclass
class Background:
    kind: str = "legacy"                       # legacy | model
    mesh: Any = None                           # 归一化后的合并 mesh
    model: Any = None                          # TriangleModel（仅 model 后端）
    transform: Optional[np.ndarray] = None     # 4x4
    grid: Any = None                           # MapGrid
    has_ground: bool = False                   # S8b-4k：模型是否自带大块地面
    ground_z: float = 0.0                      # 该地面所在高度
    ground_area_ratio: float = 0.0             # 水平地面面积 / bbox 面积
    surface: Any = None                        # S8b-6a：TerrainSurface
    layout_grid: Any = None                    # Stable placement of bases, radars and spawns


def _detect_model_ground(mesh) -> tuple[bool, float, float]:
    """S8b-4k：用"近水平三角形面积 / bbox 面积"判断模型是否自带地面。"""
    try:
        verts = np.asarray(mesh.vertices)
        tris = np.asarray(mesh.triangles)
        if len(tris) == 0:
            return False, 0.0, 0.0
        v0, v1, v2 = verts[tris[:, 0]], verts[tris[:, 1]], verts[tris[:, 2]]
        cross = np.cross(v1 - v0, v2 - v0)
        norm = np.linalg.norm(cross, axis=1)
        areas = 0.5 * norm
        horiz = norm > 1e-9
        nz = np.abs(cross[:, 2]) / np.maximum(norm, 1e-9)
        mask = horiz & (nz > 0.9)          # 近水平
        if not mask.any():
            return False, float(mesh.get_min_bound()[2]), 0.0
        zmid = (v0[:, 2] + v1[:, 2] + v2[:, 2]) / 3.0
        # 以 1 m 分箱，取水平面积最大的那一层作为"地面层"
        floor_bins = np.floor(zmid).astype(int)
        best_bin, best_area = None, -1.0
        for b in np.unique(floor_bins[mask]):
            a = float(areas[mask & (floor_bins == b)].sum())
            if a > best_area:
                best_bin, best_area = int(b), a
        sel = mask & (floor_bins == best_bin)
        ground_z = float((zmid[sel] * areas[sel]).sum() / max(1e-9, float(areas[sel].sum())))
        bb = mesh.get_axis_aligned_bounding_box()
        footprint = float((bb.max_bound[0] - bb.min_bound[0]) *
                          (bb.max_bound[1] - bb.min_bound[1]))
        ratio = best_area / max(1e-9, footprint)
        return ratio > 0.3, ground_z, ratio
    except Exception:
        return False, 0.0, 0.0


def _resolve_asset(config: dict, path: Optional[str] = None) -> str:
    """解析背景资源路径；缺失时回退默认 OBJ（默认也缺失才抛错）。"""
    if path:
        p = Path(str(path))
    else:
        vis = config.get("visual", {}) or {}
        asset = vis.get("background_asset") or DEFAULT_ASSET
        p = Path(str(asset)) if os.path.isabs(str(asset)) else (REPO / str(asset))
    if not p.exists():
        fallback = REPO / DEFAULT_ASSET
        LOGGER.warning("[Map] asset missing: %s; fallback -> %s", p, fallback)
        if not fallback.exists():
            raise FileNotFoundError(f"background asset missing: {p}")
        p = fallback
    return str(p)


def _map_params(config: dict) -> tuple[float, float, float]:
    """返回 (z_offset, min_obstacle_height, background_extent)。"""
    map_cfg = config.get("map", {}) or {}
    vis_cfg = config.get("visual", {}) or {}
    z_off = float(map_cfg.get("z_offset", 0.0) or 0.0)
    min_h = float(map_cfg.get("min_obstacle_height", 2.0) or 2.0)
    extent = float(vis_cfg.get("background_extent", 1000.0) or 1000.0)
    return z_off, min_h, extent


def _layout_grid(mesh, min_obstacle_height: float) -> MapGrid:
    g, h, cell, bounds = voxelize_mesh(mesh, min_obstacle_height=min_obstacle_height)
    return MapGrid.from_arrays(g, h, cell, bounds)


def _load_legacy(asset: str, z_offset: float, min_h: float, extent: float) -> Background:
    mesh = o3d.io.read_triangle_mesh(asset)
    if mesh.is_empty():
        raise RuntimeError(f"background asset empty: {asset}")
    mesh, T = normalize_mesh(mesh, target_extent=extent, z_offset=z_offset, return_transform=True)
    return Background(kind="legacy", mesh=mesh, model=None, transform=T,
                      layout_grid=_layout_grid(mesh, min_h))


def _transform_render_mesh(mesh, transform):
    """Keep imported split normals and UV seams after the uniform scene scale."""
    mesh.transform(transform)
    # Open3D applies the linear scale to normal vectors too. Restore unit
    # lengths before uploading the individual GLB parts to the lit shader.
    if mesh.has_vertex_normals():
        mesh.normalize_normals()
    else:
        mesh.compute_vertex_normals()


def _load_model(asset: str, z_offset: float, min_h: float, extent: float,
                build_surface: bool = False) -> Background:
    model = o3d.io.read_triangle_model(asset)
    if not model.meshes:
        raise RuntimeError(f"background model empty: {asset}")
    merged = o3d.geometry.TriangleMesh()
    for item in model.meshes:
        merged += item.mesh
    merged, T = normalize_mesh(merged, target_extent=extent, z_offset=z_offset, return_transform=True)
    # 让 add_model 的每个子网格与体素化使用同一变换
    for item in model.meshes:
        _transform_render_mesh(item.mesh, T)
    has_ground, ground_z, ratio = _detect_model_ground(merged)
    LOGGER.warning("[Ground] model_ground=%s ground_z=%.2f area_ratio=%.2f",
                   has_ground, ground_z, ratio)
    surface = None
    if build_surface:
        surface = _build_surface(merged)
    if surface is not None and surface.valid:
        up = np.cos(np.radians(30.0))
        flat = float((surface.normal_up[surface.max_z > 0] >= up).mean())
        LOGGER.warning("[Surface] grid=%dx%d max_z=%.1f flat_ratio=%.2f",
                       surface.w, surface.h, float(surface.max_z.max()), flat)
    return Background(kind="model", mesh=merged, model=model, transform=T,
                      layout_grid=_layout_grid(merged, min_h),
                      has_ground=has_ground, ground_z=ground_z, ground_area_ratio=ratio,
                      surface=surface)


def load_background(config: dict, path: Optional[str] = None) -> Background:
    """按场景与规划分辨率缓存归一化模型、布置网格和飞行高度场。"""
    vis = config.get("visual", {}) or {}
    backend = str(vis.get("background_backend", "legacy") or "legacy").strip().lower()
    asset = _resolve_asset(config, path)
    z_offset, min_h, extent = _map_params(config)

    surface_flag = bool((config.get("scene") or {}).get("surface_placement"))
    cell = float(config.get("map", {}).get("path_cell_size", 5.0))
    if not np.isfinite(cell) or cell <= 0:
        raise ValueError("map.path_cell_size must be finite and positive")
    levels = tuple(sorted(set(map(float, config.get("map", {}).get("passage_altitudes", ())))))
    if not all(np.isfinite(levels)):
        raise ValueError("map.passage_altitudes must contain finite heights")
    key = (backend, asset, z_offset, min_h, extent, surface_flag, cell, levels)
    cached = _CACHE.get(key)
    if cached is not None:
        return cached

    if backend == "model":
        bg = _load_model(asset, z_offset, min_h, extent, build_surface=surface_flag)
    else:
        bg = _load_legacy(asset, z_offset, min_h, extent)
    layout = bg.layout_grid
    layout.obstacle_height.flags.writeable = False
    bounds = (layout.min_x, layout.min_y, layout.max_x, layout.max_y)
    passages = dict.fromkeys(levels)
    roofs = rasterize_roofs(bg.mesh, cell, bounds, passages)
    ground = bg.ground_z if bg.has_ground else z_offset
    occupied = roofs >= ground + min_h
    bg.grid = MapGrid.from_arrays(occupied, np.where(occupied, roofs, 0.), cell, bounds)
    # A cliff, thin roof or raised platform is solid even with zero vertical thickness.
    bg.grid.surface_heights = roofs
    bg.grid.passage_layers = passages
    _CACHE[key] = bg
    return bg
