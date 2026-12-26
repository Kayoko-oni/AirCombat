import copy
from pathlib import Path

import open3d as o3d
import numpy as np

# 轨迹去重阈值（米）：相邻点距离小于该值视为重复点。
_PATH_DUP_EPS = 1e-6


def create_drone_mesh(position, color=(1.0, 0.0, 0.0)):
    sphere = o3d.geometry.TriangleMesh.create_sphere(radius=3.0)
    sphere.compute_vertex_normals()
    sphere.paint_uniform_color(color)
    sphere.translate(position)
    return sphere

_DRONE_ASSET_CACHE = {}


def _bake_drone_surface(mesh, material):
    """Retain panel and occlusion detail when decimating UV-mapped GLB models."""
    if not mesh.has_triangle_uvs():
        return
    uv = np.asarray(mesh.triangle_uvs)

    def sample(texture):
        pixels = np.asarray(texture)
        if pixels.ndim != 3 or pixels.shape[2] < 3 or not pixels.size:
            return None
        h, w = pixels.shape[:2]
        u, v = np.clip(uv, 0., 1.).T
        # Open3D's imported triangle UVs use the opposite vertical image origin.
        return pixels[np.rint((1-v)*(h-1)).astype(int), np.rint(u*(w-1)).astype(int), :3]/255.

    rgb = sample(getattr(material, "albedo_img", None))
    if rgb is not None:
        ao = sample(getattr(material, "ao_img", None))
        if ao is not None:
            rgb *= .18+.82*ao[:, :1]
        indices = np.asarray(mesh.triangles).ravel()
        n = len(mesh.vertices)
        count = np.maximum(1, np.bincount(indices, minlength=n))
        averaged = np.column_stack([np.bincount(indices, weights=channel, minlength=n)/count
                                    for channel in rgb.T])
        mesh.vertex_colors = o3d.utility.Vector3dVector(averaged)
    # The simplifier handles vertex attributes but does not remap UV seams.
    mesh.triangle_uvs = o3d.utility.Vector2dVector()


def _paint_airframe(mesh, color):
    """Team livery with graphite undersides, painted panels and light rotor tips."""
    vertices = np.asarray(mesh.vertices)
    lo, hi = vertices.min(axis=0), vertices.max(axis=0)
    x, y, z = ((vertices-lo)/np.maximum(hi-lo, 1e-6)).T
    # Work in normalized model space so livery does not change with map scale.
    edge = np.maximum(np.abs(x-.5), np.abs(y-.5))
    paint = np.asarray(color, dtype=float)
    carbon = np.array([.13, .17, .23])
    coverage = np.clip((z-.18)*3.4, .06, 1.)
    rgb = carbon+(paint-carbon)*coverage[:, None]
    if mesh.has_vertex_colors():
        tone = np.asarray(mesh.vertex_colors).mean(axis=1)
        rgb *= np.clip(.42+17*tone[:, None], .42, 1.05)
        inlay = np.clip(8*(tone-.065), 0., .7)
        rgb += (.88-rgb)*inlay[:, None]
    else:
        # Retain a dark centre panel and pick out the upper motor guards.
        rgb[(np.abs(x-.5) < .09) & (np.abs(y-.5) < .15)] = carbon
        rgb[(edge > .34) & (z < .35)] = carbon
    rgb[edge > .475] = [.8, .85, .92]
    # Filament's lit vertex colors are linear, while our palette is sRGB.
    rgb = np.clip(rgb, 0., 1.)
    linear = np.where(rgb <= .04045, rgb/12.92, ((rgb+.055)/1.055)**2.4)
    mesh.vertex_colors = o3d.utility.Vector3dVector(linear)


def _ducted_frame(span, color):
    """Complete the isolated motor rings of interceptor_quad.ply as one static mesh."""
    mesh = o3d.geometry.TriangleMesh()
    graphite, alloy = (.026, .042, .066), (.33, .4, .45)

    def piece(part, xyz, angle, tint):
        part.translate(-part.get_center())
        part.rotate(part.get_rotation_matrix_from_xyz((0., 0., angle)), center=(0., 0., 0.))
        part.translate(xyz)
        part.paint_uniform_color(tint)
        return part

    for i in range(4):
        theta = (i+.5)*np.pi/2
        x, y = .462*np.cos(theta), .462*np.sin(theta)
        # Struts overlap both the centre housing and the motor. Blades use
        # the measured inner radius, independent of configured vehicle size.
        mesh += piece(o3d.geometry.TriangleMesh.create_box(.39, .04, .024),
                      (.59*x, .59*y, -.008), theta, alloy)
        mesh += piece(o3d.geometry.TriangleMesh.create_box(.278, .029, .008),
                      (x, y, .012), theta+(.82 if i % 2 else -.82), graphite)
        mesh += piece(o3d.geometry.TriangleMesh.create_cylinder(.034, .045, 8, 1),
                      (x, y, .003), 0., graphite)
        mesh += piece(o3d.geometry.TriangleMesh.create_cylinder(.022, .012, 8, 1),
                      (x, y, .027), 0., color)
    mesh += piece(o3d.geometry.TriangleMesh.create_box(.112, .194, .035),
                  (0., 0., .04), 0., graphite)
    mesh += piece(o3d.geometry.TriangleMesh.create_box(.05, .114, .026),
                  (.144, 0., .021), 0., (.76, .85, .90))
    mesh.scale(span, center=(0., 0., 0.))
    mesh.compute_vertex_normals()
    return mesh


def load_drone_asset_mesh(asset_path, target_span=6.0, max_triangles=4000,
                          color=None):
    """Load one GLB/OBJ drone model, normalize it to the current drone convention.

    - glTF is Y-up; the simulation is Z-up, so rotate X +90°.
    - center at origin and scale the largest dimension to `target_span`.
    - decimate to keep tens of drones cheap to render.
    """
    frame = None
    if Path(asset_path).name.lower() == "interceptor_quad.ply" and color is not None:
        frame = _ducted_frame(float(target_span), color)
        if max_triangles > len(frame.triangles)+500:
            max_triangles -= len(frame.triangles)
        elif max_triangles > 0:
            frame = None
    key = (str(asset_path), float(target_span), int(max_triangles))
    cached = _DRONE_ASSET_CACHE.get(key)
    if cached is None:
        p = Path(str(asset_path))
        if not p.is_absolute():
            p = Path(__file__).resolve().parents[1] / p
        mesh = None
        # GLB/GLTF: use TriangleModel first. It is the same backend used for
        # city/coast backgrounds and avoids read_triangle_mesh failing on
        # skinned / material-extension glTF files.
        if p.suffix.lower() in {".glb", ".gltf"}:
            try:
                model = o3d.io.read_triangle_model(str(p))
                merged = o3d.geometry.TriangleMesh()
                for item in getattr(model, "meshes", []):
                    part = item.mesh
                    index = item.material_idx
                    if 0 <= index < len(model.materials):
                        _bake_drone_surface(part, model.materials[index])
                    merged += part
                mesh = merged
            except Exception:
                mesh = None
        if mesh is None or mesh.is_empty():
            try:
                mesh = o3d.io.read_triangle_mesh(str(p))
            except Exception:
                mesh = None
        if mesh is None or mesh.is_empty():
            raise ValueError(f"drone asset is empty or unsupported: {p}")
        mesh.remove_duplicated_vertices()
        mesh.remove_degenerate_triangles()
        # glTF Y-up -> simulation Z-up
        R = mesh.get_rotation_matrix_from_xyz((np.pi / 2.0, 0.0, 0.0))
        mesh.rotate(R, center=(0.0, 0.0, 0.0))
        mesh.compute_vertex_normals()
        bb = mesh.get_axis_aligned_bounding_box()
        size = bb.max_bound - bb.min_bound
        max_dim = float(max(size[0], size[1], size[2]))
        if max_dim > 1e-9:
            mesh.scale(float(target_span) / max_dim, center=(0.0, 0.0, 0.0))
        bb = mesh.get_axis_aligned_bounding_box()
        c = bb.get_center()
        mesh.translate([-float(c[0]), -float(c[1]), -float(c[2])])
        if int(max_triangles) > 0 and len(mesh.triangles) > int(max_triangles):
            try:
                mesh = mesh.simplify_quadric_decimation(int(max_triangles))
            except Exception:
                pass
        mesh.compute_vertex_normals()
        _DRONE_ASSET_CACHE[key] = mesh
    out = copy.deepcopy(_DRONE_ASSET_CACHE[key])
    if color is not None:
        _paint_airframe(out, color)
    if frame is not None:
        out += frame
    return out


def create_defender_model_mesh(color=(0.2, 0.8, 0.2), target_span=12.0):
    """程序化防守方六旋翼：宽机体 + 六臂，和不规则的进攻方 GLB 区分。"""
    import open3d as o3d
    import numpy as np

    arm_length = 6.2
    arm_width = 0.62
    arm_height = 0.32
    combined = o3d.geometry.TriangleMesh()

    body = o3d.geometry.TriangleMesh.create_box(width=4.4, height=3.2, depth=1.7)
    body.translate([-2.2, -1.6, -0.85])
    body.paint_uniform_color((0.28, 0.31, 0.35))
    top = o3d.geometry.TriangleMesh.create_box(width=2.3, height=1.8, depth=0.7)
    top.translate([-1.15, -0.9, 0.55])
    top.paint_uniform_color((0.18, 0.21, 0.25))
    combined += body
    combined += top

    for k in range(6):
        angle = 2.0 * np.pi * k / 6.0
        arm = o3d.geometry.TriangleMesh.create_box(
            width=arm_length, height=arm_width, depth=arm_height
        )
        # extend from the center toward +X, then rotate around Z
        arm.translate([0.0, -arm_width / 2.0, -arm_height / 2.0])
        arm.rotate(arm.get_rotation_matrix_from_xyz((0.0, 0.0, angle)),
                   center=(0.0, 0.0, 0.0))
        arm.paint_uniform_color((0.45, 0.48, 0.52))
        combined += arm

        ex = arm_length * np.cos(angle)
        ey = arm_length * np.sin(angle)
        rotor = o3d.geometry.TriangleMesh.create_sphere(radius=1.25)
        vertices = np.asarray(rotor.vertices)
        vertices[:, 2] *= 0.10
        rotor.vertices = o3d.utility.Vector3dVector(vertices)
        rotor.compute_vertex_normals()
        rotor.translate([ex, ey, 0.0])
        rotor.paint_uniform_color(color)
        combined += rotor

        hub = o3d.geometry.TriangleMesh.create_sphere(radius=0.30)
        hub.translate([ex, ey, 0.08])
        hub.paint_uniform_color((0.10, 0.10, 0.12))
        combined += hub

    sensor = o3d.geometry.TriangleMesh.create_sphere(radius=0.72)
    sensor.translate([0.0, 0.0, 0.95])
    sensor.paint_uniform_color((0.12, 0.55, 0.58))
    combined += sensor

    R = combined.get_rotation_matrix_from_xyz((np.pi, 0.0, 0.0))
    combined.rotate(R, center=(0.0, 0.0, 0.0))
    combined.compute_vertex_normals()
    # Independent size control for the defensive procedural model.
    bb = combined.get_axis_aligned_bounding_box()
    size = bb.max_bound - bb.min_bound
    max_dim = float(max(size[0], size[1], size[2]))
    if target_span and max_dim > 1e-9:
        combined.scale(float(target_span) / max_dim, center=(0.0, 0.0, 0.0))
    bb = combined.get_axis_aligned_bounding_box()
    c = bb.get_center()
    combined.translate([-float(c[0]), -float(c[1]), -float(c[2])])
    combined.compute_vertex_normals()
    return combined


_EXPLOSION_FRAME_CACHE = {}


def load_explosion_frames(asset_dir, target_span=12.0, max_triangles=2500):
    """Load the textured OBJ explosion layers (fallback: static PLY).

    Textured OBJ keeps the atlas UVs, so the original smoke/fire texture is
    preserved instead of painting every layer a solid color. The source
    `timeframe_explosion` is already Z-up, so no axis rotation is applied.
    """
    import open3d as o3d
    import numpy as np

    key = (str(asset_dir), float(target_span), int(max_triangles))
    cached = _EXPLOSION_FRAME_CACHE.get(key)
    if cached is not None:
        return cached

    p = Path(str(asset_dir))
    if not p.is_absolute():
        p = Path(__file__).resolve().parents[1] / p
    obj_files = sorted(p.glob("frame_*.obj"))
    ply_files = [] if obj_files else sorted(p.glob("frame_*.ply"))
    files = obj_files or ply_files
    if not files:
        raise ValueError(f"no explosion frame OBJ/PLY under {p}")

    meshes = []
    texture = None
    for f in files:
        if f.suffix.lower() == ".obj":
            model = o3d.io.read_triangle_model(str(f))
            if not model.meshes:
                continue
            mesh = model.meshes[0].mesh
            if texture is None and model.materials:
                try:
                    texture = model.materials[0].albedo_img
                except Exception:
                    texture = None
        else:
            mesh = o3d.io.read_triangle_mesh(str(f))
        if mesh.is_empty():
            continue
        if f.suffix.lower() != ".obj":
            # These cleanups do not preserve textured OBJ UV seams.
            mesh.remove_duplicated_vertices()
            mesh.remove_degenerate_triangles()
        if int(max_triangles) > 0 and len(mesh.triangles) > int(max_triangles):
            try:
                mesh = mesh.simplify_quadric_decimation(int(max_triangles))
            except Exception:
                pass
        mesh.compute_vertex_normals()
        meshes.append(mesh)
    if not meshes:
        raise ValueError(f"empty explosion frames under {p}")

    lo = np.array([np.inf, np.inf, np.inf])
    hi = np.array([-np.inf, -np.inf, -np.inf])
    for mesh in meshes:
        bb = mesh.get_axis_aligned_bounding_box()
        lo = np.minimum(lo, bb.min_bound)
        hi = np.maximum(hi, bb.max_bound)
    size = hi - lo
    max_dim = float(max(size[0], size[1], size[2]))
    scale = float(target_span) / max_dim if max_dim > 1e-9 else 1.0
    cx = (lo[0] + hi[0]) / 2.0
    cy = (lo[1] + hi[1]) / 2.0
    for mesh in meshes:
        mesh.scale(scale, center=(0.0, 0.0, 0.0))
        mesh.translate([-cx * scale, -cy * scale, -lo[2] * scale])

    result = (meshes, texture)
    _EXPLOSION_FRAME_CACHE[key] = result
    return result


def load_base_asset_mesh(asset_path, target_span=25.0,
                         color=(0.55, 0.50, 0.38)):
    """Load a static PLY/OBJ base model, align Z-up, bottom at z=0.

    The supplied PLY is converted from a Y-up glTF, so rotate X +90° here.
    """
    import open3d as o3d
    import numpy as np

    p = Path(str(asset_path))
    if not p.is_absolute():
        p = Path(__file__).resolve().parents[1] / p
    mesh = o3d.io.read_triangle_mesh(str(p))
    if mesh.is_empty():
        raise ValueError(f"base asset is empty or unsupported: {p}")
    mesh.remove_duplicated_vertices()
    mesh.remove_degenerate_triangles()
    R = mesh.get_rotation_matrix_from_xyz((np.pi / 2.0, 0.0, 0.0))
    mesh.rotate(R, center=(0.0, 0.0, 0.0))
    mesh.compute_vertex_normals()

    bb = mesh.get_axis_aligned_bounding_box()
    size = bb.max_bound - bb.min_bound
    max_dim = float(max(size[0], size[1], size[2]))
    if target_span and max_dim > 1e-9:
        mesh.scale(float(target_span) / max_dim, center=(0.0, 0.0, 0.0))

    bb = mesh.get_axis_aligned_bounding_box()
    c = bb.get_center()
    mesh.translate([-float(c[0]), -float(c[1]), -float(bb.min_bound[2])])
    mesh.paint_uniform_color(tuple(float(v) for v in color[:3]))
    mesh.compute_vertex_normals()
    return mesh


def create_drone_model_mesh(position=None, color=(1.0, 0.0, 0.0), drone_type=None,
                            asset_path=None, asset_types=None, target_span=6.0,
                            max_triangles=4000, defender_span=12.0):
    """创建中心在原点的无人机模型（位置参数仅用于兼容，实际不平移）。

    若提供了 `asset_path` 且当前 `drone_type` 在 `asset_types` 中，优先使用
    Data/models 下的 GLB；失败则自动回退到原来的程序化模型。
    """
    import open3d as o3d
    import numpy as np

    if asset_path:
        if isinstance(asset_types, str):
            asset_types = [asset_types]
        enabled = asset_types is None or drone_type in asset_types
        if enabled:
            try:
                return load_drone_asset_mesh(
                    asset_path, target_span=target_span,
                    max_triangles=max_triangles, color=color,
                )
            except Exception as exc:
                import logging
                logging.getLogger(__name__).warning(
                    "drone asset load failed (%s); fallback to procedural", exc)
                pass

    # Defensive types use a dedicated six-rotor silhouette instead of the
    # offensive tricopter/quadcopter asset.
    if drone_type in {"ScoutDrone", "InterceptorDrone"}:
        return create_defender_model_mesh(color, target_span=defender_span)

    arm_length = 8.0
    arm_width = 0.4
    arm_height = 0.15
    arm_x = o3d.geometry.TriangleMesh.create_box(width=arm_length, height=arm_width, depth=arm_height)
    arm_x.translate([-arm_length/2, -arm_width/2, -arm_height/2])
    arm_x.paint_uniform_color((0.6, 0.6, 0.6))
    arm_y = o3d.geometry.TriangleMesh.create_box(width=arm_width, height=arm_length, depth=arm_height)
    arm_y.translate([-arm_width/2, -arm_length/2, -arm_height/2])
    arm_y.paint_uniform_color((0.6, 0.6, 0.6))
    body = o3d.geometry.TriangleMesh.create_box(width=2.5, height=2.5, depth=1.5)
    body.translate([-1.25, -1.25, arm_height])
    body.paint_uniform_color((0.4, 0.4, 0.4))
    endpoints = [
        ( arm_length/2,  0, arm_height),
        (-arm_length/2,  0, arm_height),
        ( 0,  arm_length/2, arm_height),
        ( 0, -arm_length/2, arm_height)
    ]
    rotors = []
    motors = []
    rotor_diameter = 1.6
    rotor_thick = 0.1
    for ex, ey, ez in endpoints:
        rotor = o3d.geometry.TriangleMesh.create_sphere(radius=rotor_diameter/2)
        vertices = np.asarray(rotor.vertices)
        vertices[:, 2] *= (rotor_thick / rotor_diameter)
        rotor.vertices = o3d.utility.Vector3dVector(vertices)
        rotor.compute_vertex_normals()
        rotor.translate([ex, ey, ez])
        rotor.paint_uniform_color(color)
        rotors.append(rotor)
        motor = o3d.geometry.TriangleMesh.create_sphere(radius=0.25)
        motor.translate([ex, ey, ez])
        motor.paint_uniform_color((0.2, 0.2, 0.2))
        motors.append(motor)
    combined = arm_x + arm_y + body
    for rotor in rotors:
        combined += rotor
    for motor in motors:
        combined += motor
    R = combined.get_rotation_matrix_from_xyz((np.pi, 0, 0))
    combined.rotate(R, center=(0, 0, 0))
    combined.compute_vertex_normals()
    # 不再平移，中心在原点
    return combined

def _line_set(points, lines, colors):
    geometry = o3d.geometry.LineSet(
        points=o3d.utility.Vector3dVector(points),
        lines=o3d.utility.Vector2iVector(lines),
    )
    geometry.colors = o3d.utility.Vector3dVector(colors)
    return geometry


def batch_paths(paths):
    """Build one LineSet for (polyline, RGB) records. Never join separate tracks."""
    # Keep a separate boundary for each polyline so both fading and links restart.
    groups = [(p, color) for p, color in paths if len(p) >= 2]
    if not groups:
        return None
    points = np.concatenate([np.asarray(p, dtype=float)[:, :3] for p, _ in groups])
    counts = np.array([len(p) for p, _ in groups], dtype=np.int32)
    ids = np.repeat(np.arange(len(groups), dtype=np.int32), counts)
    finite = np.isfinite(points).all(axis=1)
    if not finite.all():
        points, ids = points[finite], ids[finite]
    if len(ids) < 2:
        return None
    # Drop duplicate consecutive samples but always keep the first point of a path.
    delta = np.diff(points, axis=0)
    keep = np.empty(len(points), bool)
    keep[0] = True
    keep[1:] = (ids[1:] != ids[:-1]) | (np.einsum("ij,ij->i", delta, delta) > _PATH_DUP_EPS**2)
    if not keep.all():
        points, ids = points[keep], ids[keep]
    ends = np.flatnonzero(ids[1:] == ids[:-1]).astype(np.int32) + 1
    if not len(ends):
        return None
    lines = np.column_stack((ends-1, ends))
    track = ids[ends]
    counts = np.bincount(track, minlength=len(groups))
    offsets = counts.cumsum()-counts
    fades = .3+.7*(np.arange(1, len(ends)+1)-offsets[track])/counts[track]
    rgb = np.asarray([color for _, color in groups], dtype=float)
    return _line_set(points, lines, np.minimum(1., rgb[track]*fades[:, None]))


def create_path_line(points, color=(1., 0., 0.)):
    pts = np.asarray(points, dtype=float)
    if pts.ndim != 2 or pts.shape[1] < 3:
        return None
    return batch_paths([(pts, color)])


def batch_dashes(links, dash_length=8., gap_length=6.):
    """Vectorize dash positions for (start, end, RGB) links, clipping the last dash."""
    if not links or dash_length <= 0 or gap_length < 0:
        return None
    start, end, colors = (np.asarray(part, dtype=float) for part in zip(*links))
    delta = end - start
    distance = np.linalg.norm(delta, axis=1)
    valid = np.isfinite(distance) & (distance > _PATH_DUP_EPS)
    if not valid.any():
        return None
    start, delta, distance, colors = (a[valid] for a in (start, delta, distance, colors))
    stride = dash_length + gap_length
    counts = np.ceil(distance/stride).astype(np.int32)
    ids = np.repeat(np.arange(len(counts)), counts)
    offsets = (np.arange(len(ids)) - (counts.cumsum()-counts)[ids])*stride
    spans = np.column_stack((offsets, np.minimum(offsets+dash_length, distance[ids])))
    points = start[ids, None, :] + (delta/distance[:, None])[ids, None, :]*spans[:, :, None]
    lines = np.arange(2*len(ids), dtype=np.int32).reshape(-1, 2)
    return _line_set(points.reshape(-1, 3), lines, colors[ids])


def create_dashed_line(start, end, color=(1., .8, 0.), dash_length=8., gap_length=6.):
    return batch_dashes([(start, end, color)], dash_length, gap_length)


def create_guts_base_mesh(position): #添加基地模型
    import open3d as o3d
    import numpy as np

    # 基座：长方体 (长40, 高5, 宽40) 注意：height 沿 Y，depth 沿 Z
    base = o3d.geometry.TriangleMesh.create_box(width=40.0, height=5.0, depth=40.0)
    base.paint_uniform_color((0.5, 0.5, 0.5))
    # 将基座中心移至原点，底部位于 y = -2.5
    base.translate([-20.0, -2.5, -20.0])

    # 穹顶：球体半径 2.5，位于基座顶面中央 (y = 2.5 处)
    dome = o3d.geometry.TriangleMesh.create_sphere(radius=12.5)
    dome.paint_uniform_color((0.2, 0.6, 0.2))
    dome.translate([0, 2.5, 0])

    # 合并
    combined = base + dome

    # 旋转：绕 X 轴转 +90 度，使原 Y 轴转向 Z 轴（适配 Z-up 世界）
    R = combined.get_rotation_matrix_from_xyz((np.pi/2, 0, 0))
    combined.rotate(R, center=(0, 0, 0))


    combined.compute_vertex_normals()
    combined.translate(position)
    return combined



