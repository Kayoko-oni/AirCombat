"""S2 几何对齐契约（E3 底面对齐 + E1 相对净空 + E2 实测）。

锁定的不变量：
1. 归一化后 mesh 底面 ≈ 0（|min_z| < 0.5），XY 包围盒中心 ≈ 原点；
2. 相对净空 0/2/5/20 的占用格数符合预期：2601 / 1175 / 1175 / 1175；
3. 净空 2 时占用格落在 [1100, 1250]，网格 61×61；
4. E2：统计 |x|>500 或 |y|>500 的障碍格数（只记录，不改 map_bounds）。
"""

from __future__ import annotations

import unittest
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
OBJ = REPO / "Data/maps/3d66.com_JJI54558918189.obj"


@unittest.skipIf(not OBJ.exists(), "缺少 3D 模型，跳过几何对齐测试")
class VoxelAlignmentTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        from utils.obj_voxelizer import voxelize_obj

        cls.voxelize_obj = staticmethod(voxelize_obj)
        cls.mesh, cls.grid, cls.height, cls.cell, cls.bounds = voxelize_obj(str(OBJ))

    def test_min_z_near_zero(self) -> None:
        min_z = float(self.mesh.get_min_bound()[2])
        self.assertLess(abs(min_z), 0.5, f"底面未对齐：min_z={min_z:.3f}")

    def test_xy_centered(self) -> None:
        bb = self.mesh.get_axis_aligned_bounding_box()
        cx = (bb.min_bound[0] + bb.max_bound[0]) / 2.0
        cy = (bb.min_bound[1] + bb.max_bound[1]) / 2.0
        self.assertLess(abs(cx), 1.0, f"XY 未居中：cx={cx:.2f}")
        self.assertLess(abs(cy), 1.0, f"XY 未居中：cy={cy:.2f}")

    def test_grid_shape_and_occupied(self) -> None:
        self.assertEqual(self.grid.shape, (61, 61))
        occupied = int(self.grid.sum())
        self.assertGreaterEqual(occupied, 1100)
        self.assertLessEqual(occupied, 1250)

    def test_clearance_levels(self) -> None:
        """净空 2/5/20 三档必须一致（地面层被干净切除）。"""
        counts = {}
        for clr in (0.0, 2.0, 5.0, 20.0):
            _, grid, _, _, _ = self.voxelize_obj(str(OBJ), min_obstacle_height=clr)
            counts[clr] = int(grid.sum())
        self.assertEqual(counts[0.0], 2601, f"净空 0 期望 2601，实际 {counts[0.0]}")
        self.assertEqual(counts[2.0], counts[5.0])
        self.assertEqual(counts[2.0], counts[20.0])
        self.assertEqual(counts[2.0], 1175)

    def test_e2_outside_half_extent(self) -> None:
        """E2：统计 |x|>500 或 |y|>500 的障碍格数（只记录，不改 map_bounds）。"""
        xs = self.bounds[0] + np.arange(self.grid.shape[0]) * self.cell
        ys = self.bounds[1] + np.arange(self.grid.shape[1]) * self.cell
        outside = (np.abs(xs)[:, None] > 500.0) | (np.abs(ys)[None, :] > 500.0)
        count = int(np.logical_and(self.grid, outside).sum())
        self.assertGreaterEqual(count, 0)
        print(f"[E2] |x|>500 或 |y|>500 的障碍格数 = {count} / {int(self.grid.sum())}")


class FlightGridTest(unittest.TestCase):
    def test_thin_deck_and_vertical_wall(self):
        from time import perf_counter
        from types import SimpleNamespace
        from algorithms.airspace import Airspace
        from utils.map_grid import MapGrid
        from utils.obj_voxelizer import rasterize_roofs
        mesh = SimpleNamespace(vertices=np.array([
            [21., 1., 30.], [39., 1., 30.], [39., 39., 30.], [21., 39., 30.],
            [30., 11., 0.], [30., 11., 30.], [30., 19., 30.]]),
            triangles=np.array([[0, 1, 2], [0, 2, 3], [4, 5, 6]]))
        g = MapGrid([], bounds=(0., 0., 60., 40.), cell_size=5.)
        layers = {15.: None}
        g.surface_heights = rasterize_roofs(mesh, 5., (0., 0., 60., 40.), layers)
        a, b = (5., 27., 15.), (55., 27., 15.)
        self.assertFalse(Airspace(g).clear(a, b))
        g.passage_layers = layers
        space = Airspace(g)
        self.assertEqual(space.route(a, b, perf_counter()+1.), [a, b])
        self.assertFalse(space.clear((5., 15., 15.), (55., 15., 15.)))
        self.assertFalse(space.clear((31., 27., 15.), (31., 27., 40.)))
        self.assertFalse(space.clear((5., 27., 26.), (55., 27., 26.)))
        fleet = Airspace(g, body_radius=8.5, half_height=1.5)
        self.assertFalse(fleet.clear(a, b))  # A rotor can reach the side wall.
        self.assertTrue(fleet.clear((5., 37., 15.), (55., 37., 15.)))
        self.assertFalse(fleet.clear((5., 37., 26.), (55., 37., 26.)))


if __name__ == "__main__":
    unittest.main()
