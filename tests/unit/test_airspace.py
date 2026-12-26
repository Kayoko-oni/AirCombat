"""Behaviour tests for 3D motion. No rendering or model files required."""
from math import dist, hypot
from time import perf_counter
from types import SimpleNamespace
import unittest

import numpy as np

from algorithms.airspace import Airspace, length
from algorithms.cbs_pathplan import cbs_velocity_window, _velocity_conflict
from algorithms.traffic import Route, Traffic
from drones.base_drone import BaseDrone
from utils.map_grid import MapGrid


def grid():
    return MapGrid([], bounds=(0, 0, 100, 100), cell_size=10.)


def wall(height, wide=False):
    g = grid()
    column = (5, slice(None) if wide else 5)
    g.obstacle_grid[column] = True
    g.obstacle_height[column] = height
    return Airspace(g)


class FlightTest(unittest.TestCase):
    a, b = (5., 55., 10.), (95., 55., 10.)

    def test_overflight_and_sloped_clearance(self):
        space = wall(40.)
        a, b = (5., 55., 70.), (95., 55., 48.)
        self.assertEqual(space.route(a, b, perf_counter()+1), [a, b])
        self.assertTrue(space.clear(a, b))
        self.assertFalse(space.clear(a, self.b))
        self.assertFalse(space.clear(self.b, a))

    def test_high_wall_detour(self):
        space = wall(200.)
        route = space.route(self.a, self.b, perf_counter()+1)
        self.assertLess(length(route), length(space.over(self.a, self.b)))
        self.assertTrue(any(p[1] != 55 for p in route))
        for a, b in zip(route, route[1:]):
            self.assertTrue(space.clear(a, b))

    def test_rotor_clearance_includes_nearby_cells_and_keeps_layout(self):
        g = MapGrid([], bounds=(0., 0., 100., 100.), cell_size=5.)
        g.obstacle_grid[10, 10] = True
        g.obstacle_height[10, 10] = 30.
        a, b = (5., 42., 10.), (95., 42., 10.)
        space = Airspace.for_fleet(g, None, 5., dict(body_radius=8.5, body_half_height=1.5,
                                                        climb_clearance=1.))
        self.assertTrue(Airspace(g).clear(a, b))
        self.assertFalse(space.clear(a, b))
        self.assertTrue(space.clear((5., 39., 10.), (95., 39., 10.)))
        self.assertEqual(space.project((44., 44., 10.))[2], 31.5)
        self.assertTrue(space.clear((5., 42., 32.), (95., 42., 32.)))
        self.assertEqual(g.obstacle_grid.sum(), 1)
        with self.assertRaises(ValueError):
            Airspace(g, body_radius=-1.)

    def test_profile_under_deadline(self):
        space = wall(40., True)
        route = space.route(self.a, self.b, perf_counter()-1)
        self.assertEqual((route[0], route[-1]), (self.a, self.b))
        self.assertGreaterEqual(max(q[2] for q in route), 45)
        for a, b in zip(route, route[1:]):
            self.assertTrue(space.clear(a, b))

    def test_descent_on_exact_boundary_stays_in_destination_column(self):
        g = MapGrid([], bounds=(0., 0., 10., 10.), cell_size=1.)
        g.obstacle_grid[1, 7] = True
        g.obstacle_height[1, 7] = 60.
        space = Airspace(g)
        a, b = (1., .5, 10.), (1.5, 8., 24.)
        path = space.over(a, b)
        self.assertEqual(path[-2][:2], b[:2])
        self.assertTrue(all(space.clear(u, v) for u, v in zip(path, path[1:])))

    def test_taut_vertical_track_keeps_bends_and_removes_dips(self):
        track = [(0., 0., 10.), (10., 0., 40.), (10., 15., 8.),
                 (25., 15., 50.), (35., 15., 10.)]
        lifted = Airspace._tauten(track)
        self.assertEqual(lifted[2], (10., 15., 45.))
        self.assertTrue(all(a[:2] == b[:2] and a[2] <= b[2] for a, b in zip(track, lifted)))
        self.assertLess(length(lifted), length(track))

    def test_lateral_search_on_a_long_corridor_avoids_two_towers(self):
        g = MapGrid([], bounds=(0., 0., 400., 200.), cell_size=5.)
        g.obstacle_grid[12:18, 12:23] = True
        g.obstacle_grid[40:55, 12:26] = True
        g.obstacle_height[g.obstacle_grid] = 210.
        space = Airspace(g)
        a, b = (5., 100., 30.), (395., 100., 30.)
        path = space.route(a, b, perf_counter()+1.)
        self.assertEqual((path[0], path[-1]), (a, b))
        self.assertLess(length(path), 1.04*dist(a, b))
        self.assertTrue(all(space.clear(u, v) for u, v in zip(path, path[1:])))

    def test_open_steps_check_rounded_destination_cells(self):
        # Adding a displacement one ULP below the cell size can still cross
        # two grid indices. A roof in that second neighbour must be checked.
        g = MapGrid([], bounds=(-120.1, -110.03, 149.8, 110.3), cell_size=5.)
        start = np.array([[134.89999999999998, -10.030000000000003, 60.]])
        velocity = np.array([[np.nextafter(5., 0.), 0., 0.]])
        end = (start + velocity)[0]
        ij = g.world_to_grid(*end[:2])
        self.assertEqual(ij[0], g.world_to_grid(*start[0, :2])[0] + 2)
        g.obstacle_grid[ij] = True
        g.obstacle_height[ij] = 90.
        space = Airspace(g)
        self.assertFalse(space.open_steps(start, velocity, 1.)[0])
        self.assertFalse(space.clear(start[0], end))

    def test_every_accepted_batch_leg_passes_the_individual_sweep(self):
        space = wall(55.)
        rng = np.random.default_rng(53)
        points = rng.uniform((0, 0, 5), (100, 100, 350), (1500, 3))
        pos = np.array([space.project(p) for p in points])
        vel = rng.uniform(-65, 65, size=pos.shape)
        for dt, preview in ((1/30, False), (.4, True)):
            ok = space.open_steps(pos, vel, dt, preview=preview)
            self.assertTrue(ok.any() and not ok.all())
            for a, b in zip(pos[ok], (pos+vel*dt)[ok]):
                self.assertTrue(space.clear(a, b), (a, b))

    def test_ceiling_and_bounds(self):
        space = wall(400., True)
        self.assertEqual(space.route(self.a, self.b, perf_counter()+1), [])
        self.assertFalse(space.clear(self.a, (-1., 55., 10.)))
        self.assertFalse(space.clear(self.a, (5., 55., 351.)))

    def test_corner_and_tunnelling(self):
        space = wall(70.)
        self.assertFalse(space.clear((45., 55., 10.), (55., 45., 10.)))
        self.assertFalse(space.clear(self.a, self.b))
        d = BaseDrone("fly", "test", list(self.a), [90., 0., 0.], max_speed=100.)
        nav = Traffic(space, 1., {})
        nav.advance(d, 1.)
        self.assertEqual(d.position, list(self.a))

    def test_offset_terrain(self):
        surface = SimpleNamespace(valid=True, min_x=17., min_y=12., cell=10.,
                                  max_z=np.array([[35.]]))
        space = Airspace(grid(), surface)
        self.assertEqual(space.project((25, 21, 0))[2], 40.)
        self.assertFalse(space.clear((1., 15., 15.), (45., 15., 15.)))

    def test_conflicting_and_separated_altitudes(self):
        p, q = (35., 50., 40.), (65., 50., 40.)
        u, v = (30., 0., 0.), (-30., 0., 0.)
        self.assertTrue(_velocity_conflict(p, u, q, v, 1., 4.))
        self.assertFalse(_velocity_conflict(p, u, (65., 50., 45.), v, 1., 4.))
        speeds = cbs_velocity_window([p, q], [u, v], [30., 30.], Airspace(grid()),
                                     4., 1., perf_counter()+1)
        self.assertIsNotNone(speeds)
        self.assertFalse(_velocity_conflict(p, speeds[0], q, speeds[1], 1., 4.))

    def test_follower_over_crest(self):
        space = wall(45., True)
        nav = Traffic(space, 1/30, {})
        d = BaseDrone("fly", "test", list(self.a), max_speed=30.)
        for tick in range(220):
            pos = tuple(d.position)
            nav.request(d, self.b, 1)
            nav.step(tick/30)
            nav.advance(d, 1/30)
            self.assertLessEqual(hypot(*d.velocity), 30.00001)
            self.assertTrue(space.clear(pos, d.position))
        self.assertLess(dist(d.position, self.b), .2)
        self.assertLess(nav.plans, 4)

    def test_moving_goal_does_not_pull_back_to_cached_cell(self):
        nav = Traffic(Airspace(MapGrid([], cell_size=5.)), 1/30, {})
        d = BaseDrone("d", "InterceptorDrone", [0., 0., 50.], [35., 0., 0.], max_speed=35.)
        for k in range(30):
            x = 3.+k*.8
            nav.request(d, (x, 0., 50.), 1)
            nav.step(k/30)
            nav.advance(d, 1/30)
            self.assertGreaterEqual(d.velocity[0], 0.)
            self.assertLessEqual(d.position[0], x+.8+1e-6)
        self.assertLess(abs(d.position[0]-27.), .1)
        self.assertEqual(nav.plans, 1)

    def test_closing_speed_brakes_before_crossing(self):
        nav = Traffic(Airspace(MapGrid([], cell_size=20.)), 1/30, {})
        d = BaseDrone("d", "InterceptorDrone", [0., 0., 50.], [35., 0., 0.], max_speed=35.)
        target = BaseDrone("a", "AttackDrone", [19., 0., 50.], [-24., 0., 0.])
        gaps = []
        for k in range(30):
            nav.request(d, target.position, 1, target=target)
            nav.step(k/30)
            nav.advance(d, 1/30)
            target.update_position(1/30)
            gaps.append(target.position[0]-d.position[0])
        self.assertGreaterEqual(min(gaps), -1e-6)
        self.assertLess(gaps[-1], .1)
        self.assertTrue(all(a >= b for a, b in zip(gaps, gaps[1:])))

    def test_reassignment_within_cooldown(self):
        nav = Traffic(Airspace(MapGrid([], cell_size=20.)), 1/30, {})
        d = BaseDrone("d", "InterceptorDrone", [0., 0., 50.], [35., 0., 0.], max_speed=35.)
        for k, x in enumerate((40., -40.)):
            target = BaseDrone(str(k), "AttackDrone", [x, 0., 50.])
            nav.request(d, target.position, 1, target=target)
            nav.step(k/30)
            nav.advance(d, 1/30)
        self.assertLess(d.velocity[0], 0.)
        self.assertEqual(d._cbs_goal, (-40., 0., 50.))

    def test_distant_reassignment_respects_cruise_turn_limit(self):
        nav = Traffic(Airspace(MapGrid([])), 1/30, dict(turn_rate_deg=180., acceleration=100.))
        d = BaseDrone("d", "test", [0., 0., 60.], [30., 0., 0.], max_speed=30.)
        target = BaseDrone("a", "test", [-200., 0., 60.])
        for tick in range(55):
            start = tuple(d.velocity)
            nav.request(d, target.position, 1, target)
            nav.step(tick/30)
            nav.advance(d, nav.dt)
            dot = sum(a*b for a, b in zip(start, d.velocity))
            self.assertGreaterEqual(dot, .9945*hypot(*start)*hypot(*d.velocity)-1e-6)
            self.assertLessEqual(dist(start, d.velocity), 100/30+1e-6)
        self.assertLess(d.velocity[0], -20.)
        self.assertLess(dist(d.position, target.position), 200.)

    def test_late_wing_clears_roof_without_reversing_to_previous_bend(self):
        nav = Traffic(wall(40., True), 1/30, dict(climb_rate=22., turn_rate_deg=180.))
        d = BaseDrone("wing", "test", [46., 55., 42.], [24., 0., 0.], max_speed=30.)
        goal = (95., 55., 25.)
        d._slot_velocity = (24., 0., -3.)
        nav.routes[id(d)] = Route([(5., 55., 42.), (44., 55., 46.),
                                   (65., 55., 46.), goal], goal, 0.)
        for tick in range(36):
            pos = tuple(d.position)
            nav.request(d, goal, 0)
            nav.step(tick/30)
            nav.advance(d, nav.dt)
            self.assertTrue(nav.space.clear(pos, d.position))
            self.assertGreaterEqual(d.velocity[0], 0.)
            self.assertLessEqual(abs(d.velocity[2]), 22.+1e-8)
        self.assertGreater(d.position[0], 65.)
        self.assertEqual(nav.stops, 0)

    def test_slow_follow_and_sudden_stop(self):
        nav = Traffic(Airspace(grid()), 1/30, {})
        d = BaseDrone("d", "test", [5., 50., 30.], [10., 0., 0.], max_speed=35.)
        target = BaseDrone("a", "test", [6.7, 50., 30.], [8., 0., 0.])
        for frame in range(40):
            if frame == 10:
                target.set_velocity([0., 0., 0.])
            nav.request(d, target.position, 1, target)
            nav.step(frame/30)
            nav.advance(d, 1/30)
            target.update_position(1/30)
            self.assertGreaterEqual(d.velocity[0], -1e-7)
            self.assertLessEqual(d.position[0], target.position[0]+1e-7)
        self.assertLess(dist(d.position, target.position), .05)

    def test_moving_goal_loses_visibility(self):
        space = wall(90.)
        nav = Traffic(space, 1/30, {})
        d = BaseDrone("d", "InterceptorDrone", [5., 55., 10.], max_speed=35.)
        for k, x in enumerate((49.9, 50.1)):
            nav.request(d, (x, 55., 10.), 1)
            nav.step(k/30)
            nav.advance(d, 1/30)
        self.assertEqual(nav.plans, 2)
        self.assertTrue(all(space.clear(a, b) for a, b in zip(d._cbs_path, d._cbs_path[1:])))

    def test_safe_tail_repair_and_periodic_refresh(self):
        nav = Traffic(wall(13., True), 1/30, dict(refresh_seconds=.1))
        d = BaseDrone("d", "test", list(self.a), max_speed=35.)
        target = object()
        for tick in range(4):
            goal = (95., 55.+tick*3., 10.)
            nav.request(d, goal, 1, target)
            nav.step(tick*.2)
            self.assertEqual(d._cbs_goal, goal)
            self.assertTrue(all(nav.space.clear(a, b)
                                for a, b in zip(d._cbs_path, d._cbs_path[1:])))
        self.assertEqual((nav.plans, nav.reused), (2, 2))

    def test_reject_tail_repair_through_new_obstacle(self):
        from algorithms.traffic import Route
        nav = Traffic(wall(80.), 1/30, {})
        a, bend, old = (5., 45., 10.), (40., 45., 10.), (95., 45., 10.)
        route = Route([a, bend, old], old, 0.)
        self.assertTrue(nav.space.clear(bend, old))
        self.assertIsNone(nav._retarget(route, a, (95., 64., 10.), 30.))
        self.assertEqual(route.points[-1], old)


    def test_one_hundred_routes(self):
        space = Airspace(grid())
        nav = Traffic(space, 1/30, {"frame_budget_ms": .3, "separation": 0.})
        fleet = [BaseDrone(str(i), "test", [2., i+.5, 30.]) for i in range(100)]
        for tick in range(110):
            for i, d in enumerate(fleet):
                nav.request(d, (90., i+.5, 30.), 1)
            nav.step(tick/30)
            for d in fleet:
                nav.advance(d, 1/30)
        self.assertEqual(nav.plans, 100)
        self.assertTrue(all(d.position[0] > 2 for d in fleet))

    def test_assignment_mask_and_los(self):
        from algorithms.auction_assign import ImprovedAuctionConfig, _build_cma_enhanced_utility
        g = wall(80.).grid
        drones = [BaseDrone(str(i), "test", list(point)) for i, point in enumerate((self.a, self.a, self.b))]
        cfg = ImprovedAuctionConfig()
        batch = _build_cma_enhanced_utility(drones[:2], drones[2:], cfg, g)
        scalar = SimpleNamespace(max_height_along_line=g.max_height_along_line)
        ref = _build_cma_enhanced_utility(drones[:2], drones[2:], cfg, scalar)
        np.testing.assert_allclose(batch, ref)
        mask = np.array([False, True])
        masked = _build_cma_enhanced_utility(drones[:2], drones[2:], cfg, g, mask)
        self.assertEqual(masked[1, 0], -cfg.out_of_range_penalty)

    def test_batch_matches_bresenham(self):
        rng = np.random.default_rng(813)
        g = grid()
        g.obstacle_height[:] = rng.random(g.obstacle_grid.shape)
        a = rng.uniform(-25, 120, (31, 3))
        b = rng.uniform(-25, 120, (39, 3))
        expected = [[g.max_height_along_line(x, y) for y in b] for x in a]
        np.testing.assert_array_equal(g.pairwise_max_height(a, b), expected)
        g.obstacle_height.flags.writeable = False
        for starts, ends in ((a, b), (a[::-1], b[2:]), (b, a)):
            expected = [[g.max_height_along_line(x, y) for y in ends] for x in starts]
            np.testing.assert_array_equal(g.pairwise_max_height(starts, ends), expected)

    def test_dense_crossing_keeps_separation_and_makes_progress(self):
        dt = 1/30
        for count in (6, 12, 32, 40):
            angles = np.arange(count)*2*np.pi/count
            radius = np.random.default_rng(23).uniform(28., 32., count) if count >= 32 else 30.
            pos = np.c_[radius*np.cos(angles), radius*np.sin(angles), np.full(count, 50.)]
            goals = pos * (-1., -1., 1.)
            fleet = [BaseDrone(str(i), "test", p.tolist(), max_speed=30.) for i, p in enumerate(pos)]
            nav = Traffic(Airspace(MapGrid([])), dt, dict(conflict_budget_ms=50,
                          acceleration=100., turn_rate_deg=180., climb_rate=22.))
            for frame in range(150):
                if frame == 20:
                    fleet.reverse()
                    goals = goals[::-1]
                for drone, goal in zip(fleet, goals):
                    nav.request(drone, goal, 0)
                nav.step(frame*dt)
                for i, drone in enumerate(fleet):
                    for other in fleet[:i]:
                        self.assertFalse(_velocity_conflict(drone.position, drone.velocity,
                                         other.position, other.velocity, dt, 4.-1e-6))
                for drone in fleet:
                    nav.advance(drone, dt)
            self.assertGreater(nav.reservations, 0)
            self.assertEqual(nav.holds, 0)
            self.assertTrue(all(dist(d.position, g) < .5 for d, g in zip(fleet, goals)))

    def test_crossing_cancels_on_new_destination(self):
        theta = np.arange(6)*np.pi/3
        start = np.c_[30*np.cos(theta), 30*np.sin(theta), np.full(6, 50.)]
        goals = start * (-1., -1., 1.)
        ds = [BaseDrone(str(i), "test", p.tolist(), max_speed=30.) for i, p in enumerate(start)]
        nav = Traffic(Airspace(MapGrid([])), 1/30, dict(conflict_budget_ms=50))
        for k in range(2):
            if k:
                goals[0] = (70., 0., 50.)
            for d, goal in zip(ds, goals):
                nav.request(d, goal, 0)
            nav.step(k/30)
            self.assertEqual(len(nav.crossings), 1-k)
            for d in ds:
                nav.advance(d, 1/30)
        self.assertEqual(ds[0]._cbs_goal, tuple(goals[0]))

    def test_group_turn_checks_obstacles_and_climb_limits(self):
        from algorithms.cbs_pathplan import crossing_schedule
        theta = np.arange(6)*np.pi/3
        offsets = np.c_[30*np.cos(theta), 30*np.sin(theta), np.zeros(6)]
        start, end = (50., 50., 10.)+offsets, (50., 50., 20.)-offsets
        args = (start, end, np.full(6, 30.))
        self.assertIsNone(crossing_schedule(*args, wall(90., True), 4., 1/30, 5., perf_counter()+1))
        points, ticks = crossing_schedule(*args, Airspace(grid()), 4., 1/30, 5., perf_counter()+1)
        steps = np.diff(np.concatenate((start[None], points)), axis=0)
        self.assertTrue((np.linalg.norm(steps, axis=2) <= ticks[:, None]+1e-8).all())
        self.assertTrue((abs(steps[:, :, 2]) <= ticks[:, None]*5/30+1e-8).all())
        np.testing.assert_array_equal(points[-1], end)

    def test_dense_turn_uses_height_only_with_headroom(self):
        from algorithms.cbs_pathplan import crossing_schedule
        theta = np.arange(32)*np.pi/16
        pos = np.c_[30*np.cos(theta), 30*np.sin(theta), np.full(32, 50.)]
        goals = pos * (-1., -1., 1.)

        def plan(space):
            path, _ = crossing_schedule(pos, goals, np.full(32, 30.), space, 4., 1/30, 22.,
                                        perf_counter()+1.)
            return np.concatenate((pos[None], path))

        layered = plan(Airspace(MapGrid([])))
        flat = plan(Airspace(MapGrid([]), minimum=49., ceiling=51.))
        self.assertGreater(np.ptp(layered[:, :, 2]), 4.)
        np.testing.assert_allclose(flat[:, :, 2], 50.)
        self.assertLess(np.linalg.norm(np.diff(layered, axis=0), axis=2).sum(),
                        np.linalg.norm(np.diff(flat, axis=0), axis=2).sum())

    def test_final_sweep_rechecks_after_a_stop(self):
        from algorithms.traffic import _guard_steps
        # The front two have no braking room left. Stopping them creates
        # a new conflict with the initially safe follower.
        p = np.array([[0., 0., 25.], [6., 0., 25.], [10., 0., 25.]])
        v = np.array([[5., 0., 0.], [5., 0., 0.], [-5., 0., 0.]])
        _guard_steps(p, v, np.zeros(3), np.full(3, 5.), 1., 4.)
        np.testing.assert_array_equal(v, np.zeros_like(v))

    def test_final_sweep_brakes_only_the_follower(self):
        from algorithms.traffic import _guard_steps
        p = np.array([[0., 0., 25.], [6., 0., 25.]])
        v = np.array([[8., 0., 0.], [3., 0., 0.]])
        self.assertEqual(_guard_steps(p, v, np.zeros(2), np.full(2, 8.), 1., 4.), 0)
        np.testing.assert_allclose(v[:, 0], [5., 3.])
        self.assertFalse(_velocity_conflict(p[0], v[0], p[1], v[1], 1., 4.))

    def test_slow_approach_limits_avoidance_speed(self):
        from algorithms.cbs_pathplan import _velocity_options
        v = (.5, 0., 0.)
        self.assertTrue(all(hypot(*w) <= .71 for _, w in _velocity_options(v, 30., 4., .65)))

    def test_repair_leg_at_wall_instead_of_stopping(self):
        nav = Traffic(wall(40., True), 1/30, {"climb_rate": 22.})
        d = BaseDrone("fly", "test", [49.99, 55., 42.], [20., 0., 0.])
        start = tuple(d.position)
        goal = (90., 55., 52.)
        nav.routes[id(d)] = Route([start, goal], goal, 0.)
        nav.advance(d, nav.dt)
        self.assertEqual((nav.rejoins, nav.stops), (1, 0))
        self.assertGreater(d.velocity[2], 0.)
        self.assertLessEqual(d.velocity[2], 22.+1e-8)
        self.assertTrue(nav.space.clear(start, d.position))
        self.assertEqual(d._cbs_path[-1], goal)

    def test_spawn_projects_newcomers_only_and_spaces_teammates(self):
        nav = Traffic(wall(40.), 1/30, {})
        fleet = [BaseDrone(str(i), "test", [55., 55., 8.]) for i in range(3)]
        fleet[0].position[2] = 45.
        nav.place_new(fleet[:1], fleet[1:], lambda d: True)
        self.assertEqual([d.position[2] for d in fleet], [45., 49., 53.])

    def test_collision_sweep_keeps_input_order_and_threshold(self):
        from Controller.collision_handler import detect_collisions
        fleet = [BaseDrone(str(i), kind, [x, 0., 40.]) for i, (kind, x) in enumerate([
            ("ScoutDrone", 8.), ("AttackDrone", 2.), ("ScoutDrone", -3.),
            ("TankDrone", 0.), ("TankDrone", 1.)])]
        fleet[-1].apply_damage(100.)
        self.assertEqual([(a.name, b.name) for a, b in detect_collisions(fleet)],
                         [("0", "1"), ("1", "2"), ("2", "3")])
