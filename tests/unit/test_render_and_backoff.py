"""CBS 失败熔断与轨迹线向量化的单元测试。"""

import unittest

import numpy as np

import main

try:  # open3d 在无显示环境下也可能可用，缺失时跳过相关用例
    import open3d  # noqa: F401

    _HAS_OPEN3D = True
except ImportError:  # pragma: no cover - 取决于运行环境
    _HAS_OPEN3D = False


class CbsFailureBackoffTest(unittest.TestCase):
    """``_note_cbs_result`` / ``_cbs_plan_allowed`` 的熔断契约。"""

    def setUp(self) -> None:
        main._reset_cbs_throttle()

    def test_backoff_blocks_planning_after_consecutive_failures(self) -> None:
        """连续失败达到阈值后，退避期内不允许再次规划。"""
        for _ in range(main._CBS_MAX_CONSECUTIVE_FAILURES):
            main._note_cbs_result(False, now=100.0)

        allowed = main._cbs_plan_allowed(now=100.0, min_interval=0.0)

        self.assertFalse(allowed)

    def test_backoff_expires_after_window(self) -> None:
        """退避窗口结束后恢复允许规划。"""
        for _ in range(main._CBS_MAX_CONSECUTIVE_FAILURES):
            main._note_cbs_result(False, now=100.0)

        allowed = main._cbs_plan_allowed(
            now=100.0 + main._CBS_FAILURE_BACKOFF_SECONDS + 0.01,
            min_interval=0.0,
        )

        self.assertTrue(allowed)

    def test_success_resets_failure_counter(self) -> None:
        """中途成功一次会清零计数，避免误熔断。"""
        main._note_cbs_result(False, now=100.0)
        main._note_cbs_result(False, now=100.0)
        main._note_cbs_result(True, now=100.0)
        main._note_cbs_result(False, now=100.0)

        allowed = main._cbs_plan_allowed(now=100.0, min_interval=0.0)

        self.assertTrue(allowed)

    def test_reset_clears_backoff(self) -> None:
        """重置接口清空计数与退避窗口。"""
        for _ in range(main._CBS_MAX_CONSECUTIVE_FAILURES):
            main._note_cbs_result(False, now=100.0)

        main._reset_cbs_throttle()
        allowed = main._cbs_plan_allowed(now=100.0, min_interval=0.0)

        self.assertTrue(allowed)


@unittest.skipUnless(_HAS_OPEN3D, "open3d 未安装，跳过渲染几何测试")
class DroneAssetTest(unittest.TestCase):
    def test_livery_is_independent_within_navigation_and_mesh_budgets(self) -> None:
        from Visual.render_utils import load_drone_asset_mesh

        for name, span in (("quadcopter.glb", 13.), ("interceptor_quad.ply", 10.)):
            with self.subTest(asset=name):
                path = "Data/models/drones/" + name
                red = load_drone_asset_mesh(path, span, 6000, (1., .1, .1))
                vertices = np.asarray(red.vertices)
                self.assertLessEqual(len(red.triangles), 6000)
                self.assertLessEqual(np.linalg.norm(vertices[:, :2], axis=1).max(), 8.5)
                self.assertLessEqual(np.abs(vertices[:, 2]).max(), 1.5)
                self.assertTrue(red.has_vertex_normals())
                self.assertTrue(red.has_vertex_colors())
                paint = np.asarray(red.vertex_colors).copy()
                self.assertTrue(np.all((paint >= 0) & (paint <= 1)))
                self.assertGreater(np.ptp(paint[:, 0]), .1)

                blue = load_drone_asset_mesh(path, span, 6000, (.1, .1, 1.))
                self.assertFalse(np.allclose(paint, np.asarray(blue.vertex_colors)))
                blue.translate((10., 0., 0.)).paint_uniform_color((0., 0., 0.))
                np.testing.assert_array_equal(paint, np.asarray(red.vertex_colors))
                rebuilt = load_drone_asset_mesh(path, span, 6000, (1., .1, .1))
                np.testing.assert_allclose(paint, np.asarray(rebuilt.vertex_colors))
                np.testing.assert_allclose(vertices, np.asarray(rebuilt.vertices))


@unittest.skipUnless(_HAS_OPEN3D, "open3d 未安装，跳过渲染几何测试")
class CreatePathLineVectorizationTest(unittest.TestCase):
    """向量化后的 ``create_path_line`` 与旧实现的语义等价性。"""

    def test_consecutive_duplicates_are_removed(self) -> None:
        """相邻重复点应被剔除，仅保留有效顶点。"""
        from Visual.render_utils import create_path_line

        points = [[0, 0, 0], [0, 0, 0], [10, 0, 0], [10, 0, 0], [20, 0, 0]]

        line_set = create_path_line(points)

        self.assertEqual(len(line_set.points), 3)

    def test_color_fade_matches_original_formula(self) -> None:
        """颜色渐隐仍按 0.3 + 0.7*(i/total) 计算。"""
        from Visual.render_utils import create_path_line

        points = [[0, 0, 0], [10, 0, 0], [20, 0, 0], [30, 0, 0]]
        color = (1.0, 0.0, 0.0)

        line_set = create_path_line(points, color=color)
        colors = np.asarray(line_set.colors)

        self.assertEqual(len(colors), 3)
        expected_first = 0.3 + 0.7 * (1 / 3)
        expected_last = 1.0
        self.assertAlmostEqual(colors[0][0], expected_first, places=6)
        self.assertAlmostEqual(colors[-1][0], expected_last, places=6)

    def test_too_few_points_returns_none(self) -> None:
        """点数不足 2 时返回 None（边界分支）。"""
        from Visual.render_utils import create_path_line

        self.assertIsNone(create_path_line([[0, 0, 0]]))
        self.assertIsNone(create_path_line([[0, 0, 0], [0, 0, 0]]))

    def test_batched_paths_restart_gradient_and_never_bridge_different_drones(self):
        from Visual.render_utils import batch_paths
        line = batch_paths([
            ([(0, 0, 3), (2, 0, 3), (2, 0, 3), (4, 0, 3)], (1., 0., 0.)),
            ([(4, 0, 3), (float("nan"), 0, 0), (8, 0, 3)], (0., 1., 0.)),
            ([(5, 3, 9)] * 2, (0., 0., 1.)),
        ])
        np.testing.assert_array_equal(line.lines, [[0, 1], [1, 2], [3, 4]])
        np.testing.assert_allclose(line.colors, [[.65, 0, 0], [1, 0, 0], [0, 1, 0]])
        self.assertTrue(np.isfinite(line.points).all())

    def test_batched_dashes_clip_at_target_and_ignore_invalid_links(self):
        from Visual.render_utils import batch_dashes
        red, blue = (1., 0., 0.), (0., 0., 1.)
        line = batch_dashes([
            ((0, 0, 0), (16, 0, 0), red),
            ((0, 0, 0), (0, 0, 0), red),
            ((1, 1, 1), (float("inf"), 1, 1), red),
            ((0, 0, 0), (0, 0, 14), blue),
        ])
        np.testing.assert_allclose(line.points, [
            [0, 0, 0], [8, 0, 0], [14, 0, 0], [16, 0, 0], [0, 0, 0], [0, 0, 8],
        ])
        np.testing.assert_array_equal(line.lines, [[0, 1], [2, 3], [4, 5]])
        np.testing.assert_allclose(line.colors, [red, red, blue])


class EffectPoolTest(unittest.TestCase):
    def test_only_visible_layers_and_reuse_after_seeking(self):
        from unittest.mock import Mock
        from Visual.effects import Explosion, ExplosionPool
        view = Mock()
        pool = ExplosionPool([object(), object(), object()], object(), .25)
        event = Explosion(3., (1., 2., 3.))
        pool.draw(view, [event], 3.)
        self.assertEqual(view._add_moving_geometry.call_count, 1)
        pool.draw(view, [event], 3.375)
        self.assertEqual(view._add_moving_geometry.call_count, 2)
        self.assertEqual(view.scene.set_geometry_transform.call_count, 2)
        pose = view.scene.set_geometry_transform.call_args.args[1]
        np.testing.assert_allclose(pose.diagonal(), [.5, .5, .5, 1.])
        pool.draw(view, [event], 3.375)
        self.assertEqual(view.scene.set_geometry_transform.call_count, 2)
        pool.draw(view, [event], 3.1)
        view.scene.show_geometry.assert_called_with("effect_1_0", False)
        pool.draw(view, [event], 3.5)
        view.scene.show_geometry.assert_called_with("effect_1_0", True)
        self.assertEqual(view._add_moving_geometry.call_count, 2)

    def test_burst_capacity_does_not_permanently_reserve_peak_vram(self):
        from unittest.mock import Mock
        from Visual.effects import Explosion, ExplosionPool
        pool, view = ExplosionPool([object()], object(), .25), Mock()
        burst = [Explosion(0., (x, 0., 3.)) for x in range(12)]
        pool.draw(view, burst, .1)
        self.assertEqual(view._add_moving_geometry.call_count, len(burst))
        pool.draw(view, [], 5.)
        self.assertEqual(view.scene.remove_geometry.call_count, 12-pool.SPARES)
        self.assertEqual(view.scene.show_geometry.call_count, pool.SPARES)
        pool.draw(view, [], 6.)
        self.assertEqual(view.scene.show_geometry.call_count, pool.SPARES)


if __name__ == "__main__":
    unittest.main()
