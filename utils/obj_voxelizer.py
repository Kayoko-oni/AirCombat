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
