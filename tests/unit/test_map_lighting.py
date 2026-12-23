"""Map lighting regressions. No window or GPU required."""
import unittest
from unittest.mock import Mock

import numpy as np

try:
    import open3d as o3d
except ImportError:
    o3d = None


@unittest.skipIf(o3d is None, "Open3D unavailable")
class MapLightingTest(unittest.TestCase):
    def test_scaled_mesh_preserves_authored_normal_directions(self):
        from utils.background_loader import _transform_render_mesh
        mesh = o3d.geometry.TriangleMesh.create_box()
        normals = np.tile([0., 1., 0.], (len(mesh.vertices), 1))
        mesh.vertex_normals = o3d.utility.Vector3dVector(normals)
        transform = np.array([[4., 0., 0., 2.], [0., 0., -4., 1.],
                              [0., 4., 0., 3.], [0., 0., 0., 1.]])
        _transform_render_mesh(mesh, transform)
        np.testing.assert_allclose(np.asarray(mesh.vertex_normals),
                                   np.tile([0., 0., 1.], (len(mesh.vertices), 1)))
        np.testing.assert_allclose(mesh.get_min_bound(), [2., -3., 3.])

    def test_missing_normals(self):
        from utils.background_loader import _transform_render_mesh
        mesh = o3d.geometry.TriangleMesh.create_box()
        _transform_render_mesh(mesh, np.diag([20., 20., 20., 1.]))
        self.assertTrue(mesh.has_vertex_normals())
        np.testing.assert_allclose(np.linalg.norm(mesh.vertex_normals, axis=1), 1.)

    def test_reapply_lighting(self):
        from Visual.open3d_display import Open3DDisplay
        view = Open3DDisplay.__new__(Open3DDisplay)
        view.scene = Mock()
        for _ in range(2):
            view._apply_map_lighting()
        scene = view.scene.scene
        self.assertEqual(scene.set_sun_light.call_count, 2)
        self.assertEqual(scene.set_indirect_light_intensity.call_count, 2)
        scene.enable_indirect_light.assert_called_with(True)
        self.assertGreater(scene.set_indirect_light_intensity.call_args.args[0], 0)

    def test_moving_objects_excluded_from_shadow_map(self):
        from Visual.open3d_display import Open3DDisplay
        view = Open3DDisplay.__new__(Open3DDisplay)
        view.scene = Mock()
        mesh, material = object(), object()
        view._add_moving_geometry("drone_1", mesh, material)
        view.scene.add_geometry.assert_called_once_with("drone_1", mesh, material)
        view.scene.scene.geometry_shadows.assert_called_once_with("drone_1", False, False)

    def test_cbs_path_is_thin_and_shadow_free_after_rebuild(self):
        from types import SimpleNamespace
        from Visual.open3d_display import Open3DDisplay

        view = Open3DDisplay.__new__(Open3DDisplay)
        view.scene = Mock()
        view.scene.has_geometry.return_value = False
        view.scene_widget = SimpleNamespace(scene=view.scene)
        view.rendering = o3d.visualization.rendering
        view.dynamic_geometries = set()
        view.enable_trails = view.enable_dashed_lines = False
        view.show_paths = True
        view.offensive_types = set()
        drone = SimpleNamespace(name="one", drone_type="InterceptorDrone", destroyed=False,
                                _cbs_path=[(0, 0, 20), (50, 50, 50)])
        for _ in range(2):
            view._rebuild_lines([drone])
            name, _, material = view.scene.add_geometry.call_args.args
            self.assertEqual(name, "cbspath_one")
            self.assertEqual(material.shader, "unlitLine")
            self.assertEqual(material.line_width, 1.0)
            view.scene.scene.geometry_shadows.assert_called_with(name, False, False)
        self.assertEqual(view.scene.scene.geometry_shadows.call_count, 2)
        view.scene.remove_geometry.assert_called_once_with("cbspath_one")
