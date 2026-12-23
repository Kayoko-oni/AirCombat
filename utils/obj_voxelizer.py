import logging

import open3d as o3d
import numpy as np

LOGGER = logging.getLogger(__name__)


def _transform_about_rotation(R, center):
    """4x4：绕 center 旋转 R。"""
    c = np.asarray(center, dtype=np.float64)
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = c - R @ c
    return T


def _transform_about_scale(s, center):
    """4x4：以 center 为基准缩放 s。"""
    c = np.asarray(center, dtype=np.float64)
    T = np.eye(4)
    T[:3, :3] *= s
    T[:3, 3] = c - s * c
    return T


def normalize_mesh(mesh, target_extent=1000.0, z_offset=0.0, return_transform=False):
    """旋转 Y->Z、缩放到 target_extent；XY 用包围盒居中，底面落到 z_offset。

    return_transform=True 时额外返回等效的 4x4 变换 T（用于把同一变换应用到
    模型的各个子网格）；默认行为与返回值保持不变。
    """
    mesh.compute_vertex_normals()
    # 旋转 Y->Z
    R = mesh.get_rotation_matrix_from_xyz((np.pi / 2, 0, 0))
    c0 = np.asarray(mesh.get_center(), dtype=np.float64)
    mesh.rotate(R, center=c0)
    mesh.compute_vertex_normals()
    # 缩放最长边到 target_extent
    bbox = mesh.get_axis_aligned_bounding_box()
    size = bbox.max_bound - bbox.min_bound
    scale = target_extent / max(size[0], size[1], size[2])
    c1 = np.asarray(bbox.get_center(), dtype=np.float64)
    mesh.scale(scale, center=c1)
    mesh.compute_vertex_normals()
    # XY 包围盒居中 + 底面到 z_offset
    bb = mesh.get_axis_aligned_bounding_box()
    cx = (bb.min_bound[0] + bb.max_bound[0]) / 2.0
    cy = (bb.min_bound[1] + bb.max_bound[1]) / 2.0
    t = np.array([-cx, -cy, -bb.min_bound[2] + float(z_offset)], dtype=np.float64)
    mesh.translate(t)
    mesh.compute_vertex_normals()
    if not return_transform:
        return mesh
    T = np.eye(4)
    T[:3, 3] = t
    T = T @ _transform_about_scale(scale, c1) @ _transform_about_rotation(R, c0)
    return mesh, T


def rasterize_roofs(mesh, cell_size, bounds, passage_layers=None):
    """Conservative triangle heights on MapGrid's own XY lattice (x first).

    Project all faces, including vertical walls, thin roofs and flat terrain.
    A cell touched on a boundary belongs to both sides. No voxel-centre rounding.
    """
    x0, y0, x1, y1 = bounds
    shape = (int((x1-x0)/cell_size)+1, int((y1-y0)/cell_size)+1)
    heights = np.full(shape, -np.inf)
    for level in passage_layers or ():
        passage_layers[level] = (np.full(shape, -np.inf), np.full(shape, np.inf))

    def accumulate(xy, top, bottom):
        np.maximum.at(heights, xy, top)
        for level, (lower, upper) in (passage_layers or {}).items():
            np.maximum.at(lower, xy, np.where(bottom <= level, top, -np.inf))
            np.minimum.at(upper, xy, np.where(top >= level, bottom, np.inf))

    vertices = np.asarray(mesh.vertices)
    faces = np.asarray(mesh.triangles)
    # Limit scratch arrays on large models. Most faces fit in a single cell.
    for first in range(0, len(faces), 16384):
        triangles = vertices[faces[first:first+16384]]
        xy = (triangles[:, :, :2] - (x0, y0)) / cell_size
        lo = np.maximum(0, np.floor(xy.min(axis=1)-1e-8).astype(int))
        hi = np.minimum(np.subtract(shape, 1), np.floor(xy.max(axis=1)+1e-8).astype(int))
        size = np.maximum(0, hi-lo+1)
        counts = size[:, 0]*size[:, 1]
        top = triangles[:, :, 2].max(axis=1)
        bottom = triangles[:, :, 2].min(axis=1)
        single = counts == 1
        accumulate(tuple(lo[single].T), top[single], bottom[single])
        counts[single] = 0
        idx = np.repeat(np.arange(len(counts)), counts)
        if not len(idx):
            continue
        offset = np.arange(len(idx)) - (counts.cumsum()-counts)[idx]
        ix, iy = np.divmod(offset, size[idx, 1])
        ix += lo[idx, 0]
        iy += lo[idx, 1]
        # The box bounds above cover the two grid axes. Test the remaining
        # separating axes (edge normals) against the cell's support interval.
        inside = np.ones(len(idx), dtype=bool)
        for k in range(3):
            a = xy[:, k]
            dx, dy = (xy[:, (k+1) % 3] - a).T
            ex, ey = (xy[:, (k+2) % 3] - a).T
            area = dx*ey-dy*ex
            center = dx[idx]*(iy+.5-a[idx, 1])-dy[idx]*(ix+.5-a[idx, 0])
            radius = (.5+1e-8)*(abs(dx[idx])+abs(dy[idx]))+1e-10
            inside &= (center+radius >= np.minimum(0., area[idx])) & (
                center-radius <= np.maximum(0., area[idx]))
        # A large sloping triangle need not raise the entire hillside to its peak.
        # Both the face maximum and the plane maximum over the box are upper bounds.
        normal = np.cross(triangles[:, 1]-triangles[:, 0], triangles[:, 2]-triangles[:, 0])
        slope = np.zeros((len(normal), 2))
        tilted = abs(normal[:, 2]) > 1e-10
        slope[tilted] = -cell_size*normal[tilted, :2]/normal[tilted, 2, None]
        sx, sy = slope[idx].T
        upper = (triangles[idx, 0, 2] + sx*(ix+(sx>0)-xy[idx, 0, 0])
                 + sy*(iy+(sy>0)-xy[idx, 0, 1]))
        z = np.where(tilted[idx], np.minimum(top[idx], upper), top[idx])
        accumulate((ix[inside], iy[inside]), z[inside], bottom[idx[inside]])
    return heights


def voxelize_mesh(mesh, cell_size=20.0, map_bounds=(-600, -600, 600, 600),
                  min_obstacle_height=2.0):
    """把已归一化的 mesh 体素化成二维障碍网格。

    低高度过滤按**相对净空**：阈值 = mesh 当前最低点 + min_obstacle_height。
    这样"地面层"总会被切掉，而不会像 `20 + z_up_offset` 那样把低矮建筑一起误删。
    """
    voxel_grid = o3d.geometry.VoxelGrid.create_from_triangle_mesh(mesh, cell_size)
    voxels = voxel_grid.get_voxels()

    min_x, max_x = map_bounds[0], map_bounds[2]
    min_y, max_y = map_bounds[1], map_bounds[3]
    w = int((max_x - min_x) / cell_size) + 1
    h = int((max_y - min_y) / cell_size) + 1
    zmin = np.full((w, h), np.inf, dtype=float)
    zmax = np.full((w, h), -np.inf, dtype=float)

    origin = voxel_grid.origin
    for v in voxels:
        cx, cy, cz = origin + v.grid_index * cell_size + cell_size / 2
        gx = int((cx - min_x) / cell_size)
        gy = int((cy - min_y) / cell_size)
        if 0 <= gx < w and 0 <= gy < h:
            if cz < zmin[gx, gy]:
                zmin[gx, gy] = cz
            if cz > zmax[gx, gy]:
                zmax[gx, gy] = cz

    # S9b：障碍判据从"绝对高度"改成"垂直厚度"——平坦高地不算障碍，建筑/树/陡崖仍算
    valid = np.isfinite(zmin)
    thickness = np.where(valid, zmax - zmin, 0.0)
    obstacle_grid = valid & (thickness >= float(min_obstacle_height))
    obstacle_height = np.where(obstacle_grid, zmax, 0.0)
    flat_skipped = int(valid.sum() - obstacle_grid.sum())
    LOGGER.info("[Voxel] occupied=%d flat_skipped=%d", int(obstacle_grid.sum()), flat_skipped)

    return obstacle_grid, obstacle_height, cell_size, (min_x, min_y, max_x, max_y)


def voxelize_obj(obj_path, target_extent=1000.0, voxel_size=20.0,
                 map_bounds=(-600, -600, 600, 600), z_offset=0.0,
                 min_obstacle_height=2.0):
    """薄封装：读 OBJ → 归一化 → 体素化（外部调用方式不变）。"""
    mesh = o3d.io.read_triangle_mesh(obj_path)
    mesh = normalize_mesh(mesh, target_extent=target_extent, z_offset=z_offset)
    grid, height, cell, bounds = voxelize_mesh(
        mesh, cell_size=voxel_size, map_bounds=map_bounds,
        min_obstacle_height=min_obstacle_height)
    return mesh, grid, height, cell, bounds
