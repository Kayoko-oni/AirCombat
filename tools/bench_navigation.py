"""固定机群规模的无窗口压力测试。运行 python tools/bench_navigation.py --scene city。
计时包含任务分配、规划、避障和移动，不含加载、渲染、生成、伤害或统计。
"""
import argparse
import json
import math
import os
from pathlib import Path
import random
import sys
from time import perf_counter

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import main
from algorithms.airspace import Airspace
from algorithms.traffic import Traffic
from drones.factory import create_attack_drone, create_scout_drone
from utils.background_loader import load_background


def check_mesh(mesh, segments, body_radius=0., half_height=0.):
    """Check rendered triangles independently of the planner, outside frame timing."""
    import open3d as o3d
    # Stretch Z so a sphere bounding the rotor cylinder also fits above low
    # roofs. Scaling mesh and rays equally preserves the hit fraction.
    scale = max(1., .4*body_radius/half_height) if half_height else 1.
    radius = math.hypot(body_radius, half_height*scale)
    model = o3d.t.geometry.TriangleMesh.from_legacy(mesh)
    model.vertex.positions.numpy()[:, 2] *= scale
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(model)
    count = hits = warnings = 0
    for k in range(0, len(segments), 16384):
        block = np.asarray(segments[k:k+16384])
        direction = block[:, 1]-block[:, 0]
        length = np.linalg.norm(direction, axis=1)
        keep = length > .002
        if not keep.any():
            continue
        start = block[keep, 0] * (1., 1., scale)
        delta = direction[keep] * (1., 1., scale)
        rays = np.ascontiguousarray(np.c_[start, delta], np.float32)
        along = scene.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy()*length[keep]
        hits += int(((along > .001) & (along < length[keep]-.001)).sum())
        count += len(along)
        if radius:
            # Every point along a step lies within a quarter step of a sample.
            # A warning means we cannot exclude contact, not a proven collision.
            samples = np.stack((start, start+.5*delta, start+delta), axis=1)
            distances = scene.compute_distance(o3d.core.Tensor(samples.astype(np.float32))).numpy()
            lower = distances.min(axis=1)-.25*np.linalg.norm(delta, axis=1)
            warnings += int((lower <= radius+1e-4).sum())
    return dict(checked_segments=count, mesh_intersections=hits, body_warnings=warnings)


def run(args):
    os.environ["AIRCOMBAT_SCENE"] = "" if args.scene == "city" else args.scene
    cfg = main.load_config(ROOT/"config.yaml")
    bg = load_background(cfg)
    random.seed(args.seed)
    np.random.seed(args.seed)
    dt = 1/cfg["simulation"]["fps"]
    ground = bg.ground_z if bg.has_ground else cfg["visual"].get("ground_z", 0.)
    nav = cfg["path_planning"]
    space = Airspace.for_fleet(bg.grid, bg.surface, ground+cfg["simulation"]["min_flight_altitude"], nav)
    traffic = Traffic(space, dt, nav)
    drones = []
    swarm = None
    if getattr(args, "formations", False):
        main._apply_scene_scale(cfg, bg.layout_grid, None, surface=bg.surface)
        main._reset_drone_name_seq()
        # Keep the count fixed. Special units can self-destruct on contact with a radar.
        cfg["simulation"].update(max_offensive=args.count//2, anti_radiation_spawn_prob=0.)
        swarm = main.SwarmController(cfg, space)
        while len(drones) < args.count//2:
            main.spawn_random_drone(cfg, drones, cfg["base"]["position"], bg.layout_grid, swarm)
    for i in range(len(drones), args.count):
        p = space.project((random.uniform(-460, 460), random.uniform(-460, 460),
                           random.uniform(15, 130)))
        factory = create_attack_drone if i < args.count//2 else create_scout_drone
        factory(str(i), list(p), cfg, drones)
    if swarm:
        defenders = drones[args.count//2:]
        swarm.deploy(defenders, defenders, cfg["base"]["position"])
        traffic.place_new([], drones, main._is_offensive)
    main._reset_assignment_throttle()
    assignment = main._build_assignment_config(cfg)
    target = cfg["base"]["position"]
    # Match main.py: strategic visibility keeps the scene layout grid.
    grid = None if bg.surface is not None else bg.layout_grid
    frames, motion = [], []
    segments = [] if getattr(args, "mesh_check", False) else None
    sharp = unsafe = peak_posts = peak_local = 0
    for k in range(args.frames):
        previous = [(tuple(d.position), tuple(d.velocity)) for d in drones]
        t = perf_counter()
        main.update_chase_strategy(drones, target, assignment, grid, base_position=target,
                                   sim_time=k*dt, traffic=traffic, swarm=swarm)
        t1 = perf_counter()
        traffic.step(k*dt)
        for drone in drones:
            traffic.advance(drone, dt)
        t2 = perf_counter()
        frames.append(1000*(t2-t))
        motion.append(1000*(t2-t1))
        if swarm:
            peak_posts = max(peak_posts, len(swarm.posts))
            peak_local = max(peak_local, len(swarm.locks))
        for d, (pos, v) in zip(drones, previous):
            if segments is not None:
                segments.append((pos, tuple(d.position)))
            unsafe += int(not space.clear(pos, d.position))
            speed0, speed1 = math.hypot(*v), math.hypot(*d.velocity)
            if min(speed0, speed1) > 1.:
                dot = sum(x*y for x, y in zip(v, d.velocity))
                sharp += int(dot < math.sqrt(.5)*speed0*speed1)
    geometry = (check_mesh(bg.mesh, segments, space.body_radius, space.half_height)
                if segments is not None else {})
    if swarm:
        geometry.update(squads=swarm.serial, peak_posts=peak_posts, peak_local_chases=peak_local)
    return dict(scene=args.scene, seed=args.seed, agents=len(drones), frames=args.frames,
                total_ms=dict(zip(("p50", "p95", "p99", "max"),
                                  np.percentile(frames, [50, 95, 99, 100]).round(3).tolist())),
                navigation_p95_ms=round(float(np.percentile(motion, 95)), 3),
                turns_over_45=sharp, blocked_steps=unsafe, stops=traffic.stops,
                planned=traffic.plans, reused=traffic.reused, deferred_agent_frames=traffic.deferred,
                cbs_groups=traffic.cbs_groups, reservation_groups=traffic.reservations,
                safety_holds=traffic.holds, repaired_legs=traffic.rejoins,
                cell_size=space.cell, **geometry)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", choices=("city", "ruined", "coast"), default="city")
    parser.add_argument("--count", type=int, default=100)
    parser.add_argument("--frames", type=int, default=300)
    parser.add_argument("--seed", type=int, default=17)
    parser.add_argument("--formations", action="store_true", help="使用编队出生和环形布防，固定机群不生成特殊机")
    parser.add_argument("--mesh-check", action="store_true", help="独立检查移动中心线与模型交点和机身净空风险")
    options = parser.parse_args()
    if options.count < 2 or options.frames < 1:
        parser.error("count >= 2 and frames >= 1 required")
    print(json.dumps(run(options), indent=2))
