"""Game formations on a flat map. No window or GLB assets required."""
import math
import random
import unittest
from itertools import combinations
from unittest.mock import patch

import main
from Controller.collision_handler import detect_collisions
from Controller.swarm_control import SwarmController
from Visual.flight_history import FlightHistory
from Visual import tactical_ui
from Visual.tactical_ui import Snapshot
from algorithms.airspace import Airspace
from algorithms.traffic import Traffic
from drones.base_drone import BaseDrone
from utils.map_grid import MapGrid


HOME = (0., 0., 0.)


def aircraft(i, x, y=0., guard=False):
    kind = "InterceptorDrone" if guard else "AttackDrone"
    return BaseDrone(str(i), kind, [x, y, 60.], max_speed=30.)


class FormationTest(unittest.TestCase):
    def setUp(self):
        self.space = Airspace(MapGrid([], cell_size=10.), body_radius=8.5)
        self.config = dict(formations=dict(squad_size=5, barrier=True, reserve_fraction=.25),
                           drones=dict(attack={}, tank={}, anti_radiation={}),
                           simulation=dict(anti_radiation_spawn_prob=0., max_offensive=7))
        self.swarm = SwarmController(self.config, self.space)
        self.wing = [aircraft(i, 0.) for i in range(5)]
        self.guards = [aircraft("D"+str(i), 40.+i, guard=True) for i in range(8)]
        names = patch.dict(main._DRONE_NAME_SEQ, clear=True)
        names.start()
        self.addCleanup(names.stop)
        self.addCleanup(random.setstate, random.getstate())
        self.addCleanup(main._reset_assignment_throttle)
        main._reset_assignment_throttle()

    def test_five_then_partial_wave_and_cap(self):
        fleet = []

        def spawn(t):
            main.spawn_random_drone(self.config, fleet, HOME, swarm=self.swarm, sim_time=t)

        spawn(0.)
        self.assertEqual(len(fleet), 5)
        self.assertEqual({d._squad_id for d in fleet}, {1})
        spawn(.5)
        self.assertEqual(len(fleet), 5)
        spawn(2.)
        spawn(4.)
        self.assertEqual(len(fleet), 7)
        self.assertEqual([d._squad_id for d in fleet[-2:]], [2, 2])

    def test_special_units_do_not_join_ordinary_squad(self):
        fleet = []
        self.config["simulation"]["anti_radiation_spawn_prob"] = 1.
        main.spawn_random_drone(self.config, fleet, HOME, swarm=self.swarm)
        self.assertEqual(len(fleet), 7)
        self.assertTrue(all(d.drone_type == "AntiRadiationDrone" for d in fleet))
        self.assertFalse(self.swarm.squads)

    def test_spawn_spacing_near_corner_and_on_short_map(self):
        for origin in ((495., 490., 60.), (211., 0., 60.)):
            self.swarm.form(self.wing, origin, HOME)
            for a, b in combinations(self.wing, 2):
                self.assertGreater(math.dist(a.position[:2], b.position[:2]), 18.)
            for d in self.wing:
                self.assertTrue(self.space.clear(d.position, d.position))

    def test_catch_up_release_and_loss_of_tip(self):
        self.swarm.form(self.wing, (400., 0., 60.), HOME)
        self.wing[0].apply_damage(1000.)
        self.wing[1].position[0] -= 15.
        orders = self.swarm.advance_squads(0.)
        self.assertEqual(len(orders), 4)
        self.assertLess(orders["1"][1], orders["2"][1])
        self.wing[1].position[:] = orders["1"][0]
        self.assertTrue(self.swarm.advance_squads(1.))
        self.assertFalse(self.swarm.advance_squads(2.1))
        self.assertTrue(all(d._squad_id is None for d in self.wing[1:]))

    def test_squad_on_real_traffic_keeps_shape_then_releases(self):
        nav = Traffic(self.space, 1/30, {})
        self.wing[0].max_speed = 20.
        self.swarm.form(self.wing, (390., 0., 60.), HOME)
        offsets = [d.position[0]-self.wing[0].position[0] for d in self.wing]
        for tick in range(450):
            main.update_chase_strategy(self.wing, HOME, traffic=nav, swarm=self.swarm,
                                       sim_time=tick/30)
            nav.step(tick/30)
            for d in self.wing:
                nav.advance(d, 1/30)
            if tick == 150:
                for d, offset in zip(self.wing, offsets):
                    self.assertAlmostEqual(d.position[0]-self.wing[0].position[0], offset, places=4)
        self.assertFalse(self.swarm.squads)
        self.assertTrue(all(d._cbs_goal == self.space.project(HOME) for d in self.wing))

    def test_outer_wing_roof_lifts_the_whole_v(self):
        grid = MapGrid([], cell_size=10.)
        cell = grid.world_to_grid(200., 44.)
        grid.obstacle_grid[cell] = True
        grid.obstacle_height[cell] = 110.
        space = Airspace(grid, body_radius=8.5)
        swarm = SwarmController(self.config, space)
        swarm.form(self.wing, (390., 0., 60.), HOME)
        squad = swarm.squads[1]
        tip, goal = squad.members[0]
        self.assertTrue(space.clear(tip.position, goal))
        self.assertGreater(max(v[2] for _, v in squad.track), 50.)
        for d, goal in squad.members:
            points = [tuple(x+y for x, y in zip(d.position, delta)) for _, delta in squad.track]
            self.assertTrue(all(space.clear(a, b) for a, b in zip(points, points[1:])))
            self.assertLess(math.dist(points[-1], goal), 1e-6)
        # Only the aircraft whose spawn position changed needs a new route.
        nav = Traffic(space, 1/30, {})
        tip.position[2] += 5.
        main.update_chase_strategy(self.wing, HOME, traffic=nav, swarm=swarm, sim_time=0.)
        nav.step(0.)
        self.assertEqual((nav.reused, nav.plans), (4, 1))
        self.assertEqual(tip._cbs_path[0], tuple(tip.position))

    def test_unavailable_shared_path_has_bounded_fallback(self):
        with patch.object(self.space, "over", return_value=[]):
            self.swarm.form(self.wing, (390., 0., 60.), HOME)
        self.assertTrue(self.swarm.advance_squads(0.))
        self.assertTrue(all(d._slot_velocity is None for d in self.wing))
        self.assertFalse(self.swarm.advance_squads(60.))

    def test_straggler_is_visible_as_a_single_contact(self):
        self.swarm.form(self.wing, (390., 0., 60.), HOME)
        self.swarm.advance_squads(0.)
        lost = self.wing[-1]
        lost.position[1] += 90.
        orders = self.swarm.advance_squads(.1)
        self.assertEqual(len(orders), 4)
        self.assertNotIn(lost.name, orders)
        self.assertIsNone(lost._slot_velocity)
        snap = Snapshot.read(self.wing, 100., [], self.config, 30)
        self.assertEqual((len(snap.squads), len(snap.contacts)), (1, 1))

    def test_fixed_posts_return_to_the_same_slot_after_a_short_chase(self):
        self.config["formations"].update(reserve_fraction=.5, fixed_fraction=.5, ring_radius=150.)
        swarm = SwarmController(self.config, self.space)
        swarm.deploy(self.guards, self.guards, HOME)
        slots = swarm.screen.copy()
        self.assertEqual(len(slots), 4)
        sentry = next(d for d in self.guards if d.name in slots)
        post = slots[sentry.name]
        self.assertEqual(tuple(sentry.position), post)
        a = aircraft("a", 0.)
        free, remaining, pairs = swarm.dispatch(self.guards, [a], HOME, {})
        self.assertEqual((len(free), remaining, pairs), (4, [a], {}))
        a.position[:] = post
        self.assertEqual(swarm.dispatch(self.guards, [a], HOME, {})[2], {sentry.name: a})
        self.assertNotIn(sentry.name, swarm.cover([d for d in self.guards if d != sentry], HOME))
        a.position[:] = (0., 0., 60.)
        sentry.position[:] = a.position
        self.assertFalse(swarm.dispatch(self.guards, [a], HOME, {})[2])
        self.assertEqual(swarm.cover(self.guards, HOME)[sentry.name], post)
        self.assertEqual(swarm.screen, slots)
        swarm.deploy(self.guards, [], HOME)
        self.assertEqual(sentry.position, a.position)

    def test_sidestep_leaves_a_temporary_echo_without_immunity(self):
        self.config["formations"]["dodge"] = True
        swarm = SwarmController(self.config, self.space)
        nav = Traffic(self.space, 1/30, {})
        a, defender = aircraft("a", 200.), aircraft("d", 170., guard=True)
        defender._assigned_target = a
        start = tuple(a.position)

        def play(t):
            swarm.play_dodges([a], [defender], t, HOME)

        play(0.)
        play(.65)
        nav.request(a, HOME, 0)
        a.position[1] += 1.
        nav.request(defender, a.position, 1, target=a)
        self.assertEqual(nav.requests[-1][1:], (start, 1, None))
        nav.step(.65)
        self.assertGreater(abs(a.velocity[1]), 5.)
        self.assertLessEqual(math.hypot(*a.velocity), a.max_speed+.001)
        defender.position[:] = a.position
        self.assertEqual(detect_collisions([a, defender]), [(a, defender)])
        play(1.5)
        self.assertIsNone(a._dodge_velocity)
        self.assertEqual(a._afterimage, start)
        play(2.)
        play(4.9)
        self.assertIsNone(a._afterimage)
        nav.request(defender, a.position, 1, target=a)
        self.assertIs(nav.requests[-1][-1], a)
        play(5.)
        self.assertEqual(a._afterimage, tuple(a.position))

    def test_radar_combines_squad_and_replays_echo_independently_of_live_state(self):
        self.config["simulation"]["spawn_rect"] = [-220, 260, -200, 240, 10]
        self.config["base"] = {"position": [20, 20, 0]}
        self.swarm.form(self.wing, (205., 0., 60.), HOME)
        lead = self.wing[0]
        lead._afterimage = tuple(lead.position)
        history = FlightHistory(30, 1)
        history.capture(self.wing, 100.)
        lead._afterimage = None
        history.seek(0., False)
        frame, hp = history.read(False)
        self.assertEqual([d._wing for d in frame], [0, -1, 1, -2, 2])
        snapshot = Snapshot.read(frame, hp, [], self.config, 30)
        self.assertEqual((snapshot.base, snapshot.reach), ((20, 20), 300))
        self.assertEqual((len(snapshot.squads), snapshot.flashes, snapshot.contacts), (1, 1, ()))
        self.assertTrue(snapshot.squads[0][2])
        lone = Snapshot.read([lead], hp, [], self.config, 30)
        self.assertEqual((len(lone.contacts), lone.squads, lone.flashes), (1, (), 0))

    def test_posts_persist_and_new_member_fills_hole(self):
        posts = self.swarm.cover(self.guards, HOME).copy()
        self.assertEqual(len(posts), 8)
        self.assertTrue(all(abs(math.hypot(*p[:2])-120.) < .01 for p in posts.values()))
        survivor = self.guards[1:]
        reduced = self.swarm.cover(survivor, HOME)
        self.assertEqual(reduced, {d.name: posts[d.name] for d in survivor})
        new = aircraft("new", 200., guard=True)
        filled = self.swarm.cover([new, *survivor], HOME)
        self.assertLess(math.dist(filled["new"], posts["D0"]), 1e-5)

    def test_guard_lock_survives_nearer_contact_and_releases_when_lost(self):
        a, b = aircraft("a", 245.), aircraft("b", 180.)
        free, tasks, pairs = self.swarm.dispatch(self.guards, [a], HOME, {})
        owner = next(iter(pairs))
        self.assertEqual((len(free), len(tasks)), (6, 0))
        a.position[0] = 261.
        _, _, pairs = self.swarm.dispatch(self.guards, [b, a], HOME, {})
        self.assertIs(pairs[owner], a)
        _, _, pairs = self.swarm.dispatch(self.guards, [b], HOME, {})
        self.assertNotIn(a, pairs.values())
        b.position[0] = 300.
        self.assertFalse(self.swarm.dispatch(self.guards, [b], HOME, {})[2])

    def test_no_duplicate_or_invisible_chase_and_replay_preserves_roles(self):
        nav = Traffic(self.space, 1/30, {})
        a, b = aircraft("a", 170.), aircraft("b", 340.)
        fleet = [*self.guards, a, b]
        for tick, visible in enumerate(([a, b], [])):
            with patch.object(main, "_radar_visible", return_value=visible):
                main.update_chase_strategy(fleet, HOME, sim_time=tick/30, traffic=nav, swarm=self.swarm)
            self.assertEqual(len(nav.requests), len(fleet))
            self.assertEqual(len({id(req[0]) for req in nav.requests}), len(fleet))
            chasing = [d._assigned_target.name for d in self.guards if d._assigned_target]
            self.assertCountEqual(chasing, [v.name for v in visible])
            self.assertEqual(len(self.swarm.posts), len(self.guards)-len(visible))
            nav.step(tick/30)
        self.swarm.form([a, b], (380., 0., 60.), HOME)
        history = FlightHistory(30, 1)
        history.capture(fleet, 100.)
        a._squad_id = None
        self.guards[0]._guard_post = None
        history.seek(0., False)
        frame, hp = history.read(False)
        snap = Snapshot.read(frame, hp, [], self.config, 30)
        self.assertEqual((len(snap.squads), len(snap.posts)), (1, 8))
        layout = tactical_ui.layout(1280, 790, 1.5)
        with patch.object(tactical_ui, "plot", wraps=tactical_ui.plot) as plot:
            panel = tactical_ui.sidebar(layout.side, layout.scale, None, snap)
            plot.assert_called_once()
            self.assertEqual(panel.image.size, layout.side[2:])

    def test_switches_preserve_legacy_spawning(self):
        cfg = dict(self.config, formations=dict(squad_size=1, barrier=False))
        controller = SwarmController(cfg, self.space)
        fleet = []
        main.spawn_random_drone(cfg, fleet, HOME, swarm=controller)
        self.assertTrue(2 <= len(fleet) <= 4)
        self.assertFalse(controller.squads)
        self.assertFalse(controller.barrier)
