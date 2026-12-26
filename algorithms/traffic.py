"""Rolling-horizon flight control for the simulator. No per-drone map copies."""
from bisect import bisect_left, insort
from dataclasses import dataclass
from math import dist, hypot
from time import perf_counter

import numpy as np

from algorithms.airspace import length
from algorithms.cbs_pathplan import cbs_velocity_window, crossing_schedule, reserve_velocity_window


_PREVIEW_SECONDS = .4
_BATCH_SWEEP_MIN = 32


@dataclass
class Route:
    points: list
    goal: tuple
    updated: float
    index: int = 1
    repairs: int = 0


def _nearby_pairs(positions, teams, reach):
    # Sort on X, then prune pairs outside the reachable strip.
    order = positions[:, 0].argsort(kind="stable")
    xs = positions[order, 0]
    counts = np.searchsorted(xs, xs+reach, side="right") - np.arange(1, len(xs)+1)
    left = np.repeat(np.arange(len(xs)), counts)
    right = np.arange(len(left)) + left + 1 - np.repeat(counts.cumsum()-counts, counts)
    i, j = order[left], order[right]
    mask = ((teams[i] == teams[j]) & (abs(positions[i, 1]-positions[j, 1]) < reach)
            & (abs(positions[i, 2]-positions[j, 2]) < reach))
    return i[mask], j[mask]


def _release_holds(positions, speeds, caps, horizon, space):
    """Break a mutual hold by sliding around the shared centre.

    A common angular velocity makes every relative velocity perpendicular
    to its separation vector, so pair distances cannot decrease along the step.
    """
    if not np.any(np.abs(speeds) > .5):
        return None
    offsets = positions-positions.mean(axis=0)
    tangent = np.c_[offsets[:, 1], -offsets[:, 0], np.zeros(len(offsets))]
    if not tangent.any():
        tangent[:, 0] = offsets[:, 2]
    rate = np.min(caps/np.maximum(np.linalg.norm(tangent, axis=1), 1e-9))
    tangent *= min(2./horizon, rate)
    for direction in (tangent, -tangent):
        if all(space.clear(a, b) for a, b in zip(positions, positions+direction*horizon)):
            return direction
    return None


def _groups(i, j):
    neighbours = {}
    for a, b in zip(i.tolist(), j.tolist()):
        neighbours.setdefault(a, set()).add(b)
        neighbours.setdefault(b, set()).add(a)
    while neighbours:
        stack = [next(iter(neighbours))]
        group = set()
        while stack:
            item = stack.pop()
            if item not in group:
                group.add(item)
                stack.extend(neighbours.pop(item))
        yield sorted(group)


def _approach(p, v, horizon):
    """Time and relative position at closest approach within the prediction window."""
    t = np.clip(-np.einsum('ij,ij->i', p, v) /
                np.maximum(1e-12, np.einsum('ij,ij->i', v, v)), 0., horizon)
    return t, p+t[:, None]*v


def steer_traffic(positions, velocities, teams, separation, horizon, space, caps,
                  budget=.0015, stats=None, goals=None, coordinated=None):
    """Resolve predicted same-team conflicts within a shared wall-clock budget."""
    if len(positions) < 2 or separation <= 0:
        return
    i, j = _nearby_pairs(positions, teams, separation + 2*horizon*caps.max())
    if coordinated is not None:
        keep = (coordinated[i] == 0) | (coordinated[i] != coordinated[j])
        i, j = i[keep], j[keep]
    if not len(i):
        return
    p = positions[i] - positions[j]
    v = velocities[i] - velocities[j]
    t, closest = _approach(p, v, horizon)
    distance = np.linalg.norm(closest, axis=1)
    near = distance < separation
    if not near.any():
        return
    # Split the predicted conflict graph, processing imminent encounters first.
    deadline = perf_counter() + budget
    pairs = np.flatnonzero(near)
    pairs = pairs[np.argsort(t[pairs], kind="stable")]
    solved = np.zeros(len(positions), dtype=bool)
    for ids in _groups(i[pairs], j[pairs]):
        if perf_counter() >= deadline:
            break
        xyz = positions[ids].tolist()
        if any(dist(x, y) < separation for k, x in enumerate(xyz) for y in xyz[:k]):
            continue
        args = (xyz, velocities[ids].tolist(), caps[ids].tolist(), space, separation, horizon)
        result = cbs_velocity_window(*args, deadline) if len(ids) <= 5 else None
        if result is None and perf_counter() < deadline:
            result = reserve_velocity_window(*args, deadline)
            if stats is not None:
                stats.reservations += 1
        elif result is not None and stats is not None:
            stats.cbs_groups += 1
        if result is not None:
            if not any(any(v) for v in result) and (goals is None or any(
                    dist(goals[ids[0]], goals[k]) >= separation for k in ids[1:])):
                release = _release_holds(positions[ids], velocities[ids], caps[ids], horizon, space)
                if release is not None:
                    result = release
            velocities[ids] = result
            solved[ids] = True
    near &= ~solved[i]
    if not near.any():
        return
    d = distance[near]
    direction = closest[near] / np.maximum(d[:, None], 1e-8)
    # Head-on ties: both aircraft pass on their right.
    # For a converging group already inside the radius, separate along
    # current offsets instead of alternating sides every frame.
    offsets = p[near]
    current = np.linalg.norm(offsets, axis=1)
    overlap = (current < separation) & (current > 1e-6)
    direction[overlap] = offsets[overlap] / current[overlap, None]
    ties = (d < 1e-5) & ~overlap
    if ties.any():
        rel = v[near][ties]
        side = np.column_stack((rel[:, 1], -rel[:, 0], np.zeros(len(rel))))
        norms = np.linalg.norm(side, axis=1)
        side[norms < 1e-6] = (1, 0, 0)
        direction[ties] = side / np.where(norms[:, None] < 1e-6, 1., norms[:, None])
    change = direction * ((separation-d)*0.55 / np.maximum(t[near], .14))[:, None]
    correction = np.zeros_like(velocities)
    np.add.at(correction, i[near], change)
    np.add.at(correction, j[near], -change)
    counts = np.bincount(np.r_[i[near], j[near]], minlength=len(positions))
    velocities += correction / np.maximum(1, counts[:, None])


def _guard_steps(pos, speed, teams, caps, dt, separation):
    """Recheck actual commands across groups, including capped and retried moves.

    First shorten closing steps. Every new endpoint remains on a swept leg.
    If another pair is affected, stop both parties and recheck until stable.
    """
    if separation <= 0 or len(pos) < 2:
        return 0
    i, j = _nearby_pairs(pos, teams, separation+2*dt*caps.max())
    if not len(i):
        return 0
    p = pos[i]-pos[j]
    limit = np.minimum(np.einsum("ij,ij->i", p, p), separation**2) - 1e-9
    stopped = 0
    braking = True
    while True:
        v = speed[i]-speed[j]
        _, delta = _approach(p, v, dt)
        unsafe = np.einsum("ij,ij->i", delta, delta) < limit
        if not unsafe.any():
            return stopped
        if braking:
            braking = False
            # Allocate the spare radial distance only to closing aircraft.
            # A leader moving away can keep flying even if a follower brakes.
            left, right = i[unsafe], j[unsafe]
            axis = p[unsafe]
            gap = np.linalg.norm(axis, axis=1)
            # Keep a small margin so rounding does not put the group inside
            # the separation radius at the start of the next CBS window.
            room = gap*np.maximum(0., gap-separation-1e-7)/dt
            a = -np.einsum("ij,ij->i", axis, speed[left])
            b = np.einsum("ij,ij->i", axis, speed[right])
            fraction = (room-np.minimum(0., a)-np.minimum(0., b)) / np.maximum(
                1e-12, np.maximum(0., a)+np.maximum(0., b))
            scale = np.ones(len(pos))
            np.minimum.at(scale, left, np.where(a > 0., fraction, 1.))
            np.minimum.at(scale, right, np.where(b > 0., fraction, 1.))
            speed *= scale[:, None]
            stopped += int((scale == 0.).sum())
            continue
        hold = np.unique(np.r_[i[unsafe], j[unsafe]])
        speed[hold] = 0.
        stopped += len(hold)


class Traffic:
    def __init__(self, space, dt, config):
        self.space = space
        self.dt = dt
        self.budget = max(.0001, config.get("frame_budget_ms", 6.)/1000)
        self.per_route = max(.0001, config.get("route_budget_ms", 1.5)/1000)
        self.cooldown = max(dt, config.get("refresh_seconds", .45))
        self.separation = max(0., config.get("separation", 4.))
        self.horizon = max(dt, config.get("conflict_horizon", .65))
        self.conflict_budget = max(0., config.get("conflict_budget_ms", 1.5)/1000)
        self.cbs_groups = self.reservations = self.holds = self.rejoins = 0
        self.crossings = []
        self.commands = {}
        self.blend = min(1., dt/max(dt, config.get("smoothing_seconds", .12)))
        self.turn_step = np.deg2rad(max(0., config.get("turn_rate_deg", 0.)))*dt
        self.accel_step = max(0., config.get("acceleration", 0.))*dt
        self.climb_rate = max(0., config.get("climb_rate", 0.))
        self.routes = {}
        self.requests = []
        self.cruise_speeds = {}
        self.tracks = {}
        self.plans = 0
        self.reused = 0
        self.deferred = 0
        self.stops = 0

    def stats(self):
        return dict(plans=self.plans, reused=self.reused, deferred=self.deferred, stops=self.stops, rejoins=self.rejoins,
                    cbs_groups=self.cbs_groups, reservations=self.reservations, holds=self.holds)

    def place_new(self, existing, newcomers, team_of):
        """Project once before the first draw and separate same-team spawns."""
        if not newcomers:
            return
        occupied = {True: [], False: []}
        for drone in existing:
            if not drone.destroyed:
                occupied[team_of(drone)].append(drone.position)
        for drone in newcomers:
            peers = occupied[team_of(drone)]
            x, y, z = self.space.project(drone.position)
            # A vertical relocation changes neither the horizontal spawn band
            # nor the projected floor. Check both sides near the ceiling.
            step = max(1., self.separation)
            bottom = self.space.project((x, y, self.space.minimum))[2]
            for offset in range(int((self.space.ceiling-bottom)/step)+1):
                choices = (z+offset*step, z-offset*step) if offset else (z,)
                found = next((h for h in choices if bottom <= h <= self.space.ceiling and
                              all(dist((x, y, h), p) >= self.separation for p in peers)), None)
                if found is not None:
                    z = found
                    break
            drone.position[:] = x, y, z
            peers.append(drone.position)

    def request(self, drone, goal, team, target=None, *, cruise_speed=None):
        echo = getattr(target, "_afterimage", None)
        if team == 1 and echo is not None:
            goal, target = echo, None
        self.requests.append((drone, tuple(goal[:3]), team, target))
        if cruise_speed is not None:
            self.cruise_speeds[id(drone)] = max(0., min(drone.max_speed, cruise_speed))

    def _cruise(self, previous, velocity, cruise):
        """Smooth cruise commands. Braking, avoidance and clearance take priority."""
        if self.turn_step:
            vx, vy = previous[:, 0], previous[:, 1]
            active = cruise & (vx*vx+vy*vy > 1.)
            heading = np.arctan2(vy, vx)
            change = (np.arctan2(velocity[:, 1], velocity[:, 0])-heading+np.pi) % (2*np.pi)-np.pi
            limited = active & (abs(change) > self.turn_step)
            if limited.any():
                angle = heading[limited]+np.sign(change[limited])*self.turn_step
                speed = np.hypot(velocity[limited, 0], velocity[limited, 1])
                velocity[limited, 0] = speed*np.cos(angle)
                velocity[limited, 1] = speed*np.sin(angle)
        if self.accel_step:
            delta = velocity-previous
            norm = np.linalg.norm(delta, axis=1)
            limited = cruise & (norm > self.accel_step)
            velocity[limited] = previous[limited]+delta[limited]*(self.accel_step/norm[limited, None])

    def _settle(self, velocity, teams, goals, terminal, target_speed, distance, caps):
        """Nearest arrival wins a shared endpoint. Ties keep the request order."""
        r = self.separation
        if r <= 0:
            return
        local = np.flatnonzero(terminal & (distance < 2*r) & (target_speed <= 1.))
        owners = {}
        for i in local[np.argsort(distance[local], kind="stable")].tolist():
            # Index the already claimed positions by team and X. A patrol
            # ring has many parked aircraft, but very few within one strip.
            claimed = owners.setdefault(teams[i], [])
            point = goals[i]
            left = bisect_left(claimed, (point[0]-r,))
            right = bisect_left(claimed, (point[0]+r,), left)
            if not any(dist(point, q) < r for q in claimed[left:right]):
                insort(claimed, point)
                if distance[i] >= .05:
                    continue
            velocity[i] = 0.
            caps[i] = 0.

    def _waypoint(self, pos, route, goal, speed):
        points = route.points
        if not points:
            return pos
        k = route.index
        # Once a shortcut passes a bend, never steer back to that old bend.
        # Near a crest, proximity alone does not authorize skipping the climb.
        if k == len(points)-1 and points[k] == goal:
            return goal
        radius = max(2., speed*.38)
        while k+1 < len(points):
            a, b = points[k], points[k+1]
            if dist(pos, a) >= radius:
                # A displaced formation can pass a backup waypoint outside its
                # capture radius. Skip it only with a clear forward connection.
                if (pos[0]-a[0])*(b[0]-a[0]) + (pos[1]-a[1])*(b[1]-a[1]) <= 0.:
                    break
            if not self.space.clear(pos, b):
                break
            k += 1
        route.index = k
        if k == len(points)-1:
            # Track a moving endpoint without rebuilding an otherwise valid path.
            if goal != points[k] and dist(goal, points[k]) < self.space.cell:
                if self.space.clear(pos, goal):
                    return goal
            return points[k]
        # Look ahead through a bend only if the chord clears the terrain.
        remain = dist(pos, points[k])
        if remain < radius:
            a, b = points[k], points[k+1]
            f = min(1., (radius-remain)/max(1e-8, dist(a, b)))
            chord = tuple(x+(y-x)*f for x, y in zip(a, b))
            if self.space.clear(pos, chord):
                return chord
        return points[k]

    def _retarget(self, route, pos, goal, speed):
        """Keep verified bends for small endpoint motion, with periodic full refresh."""
        if (route is None or route.repairs >= 2 or route.index >= len(route.points)-1
                or dist(route.goal, goal) > max(2*self.space.cell, speed*self.cooldown)):
            return None
        bends = route.points[route.index:-1]
        if not self.space.clear(pos, bends[0]):
            return None
        if len(bends) > 1 and self.space.clear(bends[-2], goal):
            bends.pop()
        elif not self.space.clear(bends[-1], goal):
            return None
        # Unchanged interior legs were already swept on this static map.
        path = [pos, *bends, goal]
        return path if length(path) <= 1.10*dist(pos, goal) else None

    def _coordinate(self, batch, pos, goals, desired, velocity, teams, caps, eligible, deadline):
        """Retain a coordinated turn only while every participant stays on course."""
        groups = np.zeros(len(pos), dtype=int)
        live = []
        keys = [(id(d), team, d.max_speed) for d, _, team, _ in batch]
        destinations = np.asarray(goals)

        def apply(ids, members, ends, ticks):
            command = (ends[0]-pos[ids])/(ticks[0]*self.dt)
            velocity[ids] = command
            groups[ids] = ids[0]+1
            ticks[0] -= 1
            if not ticks[0]:
                ends, ticks = ends[1:], ticks[1:]
            if len(ticks):
                live.append((members, pos[ids]+command*self.dt, ends, ticks))

        if self.crossings:
            index = {k: i for i, k in enumerate(keys)}
            for members, expected, ends, ticks in self.crossings:
                ids = [index.get(k, -1) for k in members]
                if (-1 not in ids and eligible[ids].all() and np.array_equal(destinations[ids], ends[-1])
                        and np.max(np.abs(pos[ids]-expected)) < 1e-6):
                    apply(ids, members, ends, ticks)
        self.crossings = live
        free = np.flatnonzero(eligible & (groups == 0))
        if len(free) >= 6 and perf_counter() < deadline:
            horizon = 2*self.horizon
            a, b = _nearby_pairs(pos[free], teams[free], self.separation+2*horizon*caps.max())
            i, j = free[a], free[b]
            p = pos[i]-pos[j]
            v = desired[i]-desired[j]
            _, d = _approach(p, v, horizon)
            near = np.einsum('ij,ij->i', d, d) < self.separation**2
            if near.sum() >= 5:
                for ids in _groups(i[near], j[near]):
                    if perf_counter() >= deadline:
                        break
                    if len(ids) < 6:
                        continue
                    plan = crossing_schedule(pos[ids], destinations[ids], caps[ids], self.space,
                                             self.separation, self.dt, self.climb_rate, deadline)
                    if plan is not None:
                        apply(ids, [keys[k] for k in ids], *plan)
                        self.reservations += 1
        return groups if groups.any() else None

    def step(self, now):
        self.commands.clear()
        batch, self.requests = self.requests, []
        if not batch:
            self.cruise_speeds.clear()
            self.crossings.clear()
            self.routes.clear()
            self.tracks.clear()
            return
        space = self.space
        positions, goals, speeds, teams = [], [], [], []
        pending = []
        live = {}
        tracks = {}
        drift = np.zeros((len(batch), 3))
        for idx, (drone, goal, team, target) in enumerate(batch):
            pos = space.project(drone.position)
            if pos[2] > space.ceiling:
                drone.set_velocity([0., 0., 0.])
                pos = (*pos[:2], space.ceiling)
            drone.position[:] = pos
            positions.append(pos)
            goals.append(space.project(goal))
            speeds.append(drone.max_speed)
            teams.append(team)
            key = id(drone)
            route = self.routes.get(key)
            if team == 0 and route is not None and goals[-1] != route.goal:
                # A new fixed destination invalidates its old route immediately.
                route = None
                drone._cbs_path = drone._cbs_goal = None
            if team == 0 and getattr(drone, "_slot_route", None):
                path, drone._slot_route = drone._slot_route, None
                # Spawn separation may have lifted a wing since the V was built.
                if path[0] == pos and path[-1] == goals[-1]:
                    route = Route(path, goals[-1], now)
                    drone._cbs_path, drone._cbs_goal = path, goals[-1]
                    self.reused += 1
            if team == 1:
                # Sample the live endpoint independently of the expensive route refresh.
                end = goals[-1]
                previous = self.tracks.get(key)
                changed = previous is None or previous[0] is not target or now < previous[2]
                tracks[key] = (target, end, now)
                if not changed:
                    elapsed = now-previous[2]
                    travel = dist(previous[1], end)
                    if 0 < elapsed <= 2*self.dt and travel <= elapsed*drone.max_speed*1.25:
                        # A reported stop can precede the first stationary position sample.
                        reported = getattr(target, "velocity", None)
                        if travel and (reported is None or dist(pos, end) >= 2. or any(reported)):
                            drift[idx] = [(b-a)/elapsed for a, b in zip(previous[1], end)]
                    elif travel > max(space.cell, 2*drone.max_speed*self.dt):
                        changed = True
                if changed and target is not None:
                    # Use the current sample until two positions are available.
                    drift[idx] = getattr(target, "velocity", (0., 0., 0.))
                if changed:
                    # A new assignment cannot reuse a path for the previous target,
                    # even if this frame's search budget has already been consumed.
                    route = None
                    drone._cbs_path = drone._cbs_goal = None
                if route is not None and route.goal != end:
                    if space.clear(pos, end):
                        route = Route([pos, end], end, now)
                        drone._cbs_path, drone._cbs_goal = route.points, end
                    elif route.points and route.index >= len(route.points)-1:
                        # Lost line of sight: do not follow an obsolete final leg.
                        route = None
                        drone._cbs_path = drone._cbs_goal = None
            if route is not None:
                live[key] = route
            if route is None or now < route.updated:
                pending.append((-1e9, idx))
            elif now-route.updated >= self.cooldown and (
                    not route.points or dist(route.goal, goals[-1]) > max(1., space.cell*.2)):
                pending.append((route.updated, idx))
        self.tracks = tracks
        self.routes = live
        # Oldest jobs first. A burst of spawns must not cause 100 A* runs in one frame.
        deadline = perf_counter()+self.budget
        for order, (_, idx) in enumerate(sorted(pending)):
            start = perf_counter()
            if start >= deadline:
                self.deferred += len(pending)-order
                break
            drone = batch[idx][0]
            # Reserve time for the rest of this frame's queue. Even with no
            # search time left, route() can compute its vertical profile.
            allowance = min(self.per_route, (deadline-start)/(len(pending)-order))
            old = self.routes.get(id(drone))
            path = self._retarget(old, positions[idx], goals[idx], speeds[idx])
            if path is None:
                path = space.route(positions[idx], goals[idx], start+allowance)
                self.plans += 1
                repairs = 0
            else:
                repairs = old.repairs+1
                self.reused += 1
            self.routes[id(drone)] = Route(path, goals[idx], now, repairs=repairs)
            drone._cbs_path = path
            drone._cbs_goal = path[-1] if path else None

        aims, terminal, tracking = [], [], []
        for i, (drone, _, team, _) in enumerate(batch):
            route = self.routes.get(id(drone))
            aims.append(self._waypoint(positions[i], route, goals[i], speeds[i])
                        if route else positions[i])
            terminal.append(not route or route.index >= len(route.points)-1)
            tracking.append(team == 1 and terminal[-1] and aims[-1] == goals[i])
        pos = np.asarray(positions, dtype=float)
        delta = np.asarray(aims)-pos
        caps = np.asarray(speeds, dtype=float)
        distance = np.linalg.norm(delta, axis=1)
        final = np.asarray(terminal)
        gain = np.where(final, min(1/self.dt, 6.), 1/self.dt)
        # Formation pace is a cruise preference. Avoidance retains the full speed range.
        cruise = caps
        if self.cruise_speeds:
            cruise = np.asarray([self.cruise_speeds.get(id(item[0]), limit)
                                 for item, limit in zip(batch, speeds)])
            self.cruise_speeds.clear()
        desired = delta * np.minimum(gain, cruise/np.maximum(distance, 1e-9))[:, None]
        # Near a moving endpoint damp relative motion, not world velocity.
        # For constant target velocity the uncapped error becomes (1-gain*dt)*error.
        pursuit = np.asarray(tracking)
        relative = delta*gain[:, None] + drift
        target_speed = np.linalg.norm(drift, axis=1)
        near = pursuit & (distance <= (caps + target_speed)/gain)
        desired[near] = relative[near]
        prev = np.asarray([d.velocity for d, _, _, _ in batch], dtype=float)
        # Filter small corrections when following stop-and-go traffic. Keep
        # immediate braking for fast approaches and abrupt target changes.
        slow = near & (distance < 2.) & (target_speed < .35*caps)
        slow &= np.einsum("ij,ij->i", prev, prev) < (.35*caps)**2
        moving_away = pursuit & (~slow | (target_speed == 0.)) & (np.einsum("ij,ij->i", prev, delta) < 0.)
        # A distant reassignment has room for a real turn. Keep the incoming
        # heading for the yaw limiter and slow down as the new leg is acquired.
        turning = moving_away & (distance > caps*self.horizon) & (self.turn_step > 0.)
        prev[moving_away & ~turning] = 0.
        velocity = prev + self.blend*(desired-prev)
        if turning.any():
            velocity[turning] = .6*desired[turning]
        # Slot and sidestep commands already vary continuously with game time.
        # Feed them through the normal turn, acceleration and clearance limits.
        for i, (drone, _, team, _) in enumerate(batch):
            if team != 0:
                continue
            slot = getattr(drone, "_slot_velocity", None)
            dodge = getattr(drone, "_dodge_velocity", None)
            if slot is not None:
                velocity[i] = desired[i] = slot
            if dodge is not None:
                velocity[i, :2] = desired[i, :2] = dodge
        # Brake near endpoints, even when the previous command was at full speed.
        close = (distance < caps*self.dt*2) | (final & (distance < .15*caps))
        close |= near
        # Preserve room for a local sidestep and immediate recovery from a hold.
        self._cruise(prev, velocity, (distance > caps*self.horizon) & ~close)
        brake = close & ~slow
        velocity[brake] = desired[brake]
        if slow.any():
            # Smoothing must not carry a follower past the predicted endpoint.
            # Bound relative travel to half the remaining error in this tick.
            correction = velocity[slow]-drift[slow]
            travel = np.linalg.norm(correction, axis=1)*self.dt
            ratio = np.minimum(1., .5*distance[slow]/np.maximum(1e-9, travel))
            velocity[slow] = drift[slow]+ratio[:, None]*correction
            caps[slow] = np.minimum(caps[slow], np.linalg.norm(velocity[slow], axis=1))
        velocity *= np.minimum(1., caps/np.maximum(np.linalg.norm(velocity, axis=1), 1e-9))[:, None]
        if self.climb_rate:
            velocity *= np.minimum(1., self.climb_rate/np.maximum(np.abs(velocity[:, 2]), 1e-9))[:, None]
        teams = np.asarray(teams)
        direct = np.asarray([a == b for a, b in zip(aims, goals)])
        # Preview only cruise motion. CBS and the final sweep see the revised
        # velocity, and the unplanned movement path in advance() stays intact.
        if not space.bands:
            preview = (distance > caps*self.dt) & (~direct | turning | (teams == 0))
            if len(batch) >= _BATCH_SWEEP_MIN:
                preview &= ~space.open_steps(pos, velocity, _PREVIEW_SECONDS, preview=True)
            for i in np.flatnonzero(preview):
                velocity[i] = self._terrain_velocity(positions[i], velocity[i].tolist(), goals[i])
        self._settle(velocity, teams, goals, direct, target_speed, distance, caps)
        budget, coordinated = self.conflict_budget, None
        # Only short legs to distinct stationary goals can use a synchronized turn.
        # Avoid a second conflict graph for flights to a common base.
        if budget and self.separation and len(batch) >= 6:
            eligible = direct & (caps > 0.) & (distance <= 4*self.horizon*caps)
            eligible &= np.asarray([item[3] is None for item in batch])
            if self.crossings or len({goals[k] for k in np.flatnonzero(eligible)}) >= 6:
                deadline = perf_counter()+budget
                coordinated = self._coordinate(batch, pos, goals, desired, velocity, teams,
                                               caps, eligible, deadline)
                budget = max(0., deadline-perf_counter())
        else:
            self.crossings.clear()
        steer_traffic(pos, velocity, teams, self.separation, self.horizon, space, caps,
                      budget, self, goals, coordinated)
        velocity *= np.minimum(1., caps/np.maximum(np.linalg.norm(velocity, axis=1), 1e-9))[:, None]
        if len(batch) >= _BATCH_SWEEP_MIN:
            swept = space.open_steps(pos, velocity, self.dt)
            if self.climb_rate:
                swept &= np.abs(velocity[:, 2]) <= self.climb_rate
            remaining = np.flatnonzero(~swept)
        else:
            remaining = range(len(batch))
        for i in remaining:
            velocity[i] = self._static_step(batch[i][0], positions[i], velocity[i].tolist(), self.dt)
        self.holds += _guard_steps(pos, velocity, teams, caps, self.dt, self.separation)
        for (drone, _, _, _), point, v in zip(batch, positions, velocity.tolist()):
            drone.set_velocity(v)
            self.commands[id(drone)] = (point, tuple(drone.velocity))

    def _terrain_velocity(self, pos, velocity, goal):
        """Lift an incoming velocity over the next roof without reversing course."""
        x, y, z = pos
        vx, vy, vz = velocity
        speed = hypot(vx, vy, vz)
        span = min(_PREVIEW_SECONDS, dist(pos, goal)/max(speed, 1e-8))
        if span <= self.dt or min(z, z+vz*span) >= self.space.peak:
            return velocity
        end = (x+vx*span, y+vy*span)
        if not (self.space.x0 <= end[0] <= self.space.x1 and self.space.y0 <= end[1] <= self.space.y1):
            return velocity
        dz = vz*span
        # When climbing, clear a roof on entry. When descending, stay above
        # it until the exit. Uniform scaling preserves the resulting slope.
        for lo, hi, floor in self.space.spans(pos, end):
            gap = floor-z
            fraction = lo if gap > 0. else hi
            if dz*fraction+1e-6 < gap:
                dz = gap/max(1e-8, fraction)
        if dz <= vz*span:
            return velocity
        up = dz/span
        factor = min(1., speed/max(1e-8, hypot(vx, vy, up)))
        if self.climb_rate and up > self.climb_rate:
            factor = min(factor, self.climb_rate/up)
        return [vx*factor, vy*factor, up*factor]

    def _static_step(self, drone, pos, velocity, dt):
        if self.climb_rate and abs(velocity[2]) > self.climb_rate:
            factor = self.climb_rate/abs(velocity[2])
            velocity = [v*factor for v in velocity]
        step = pos[0]+velocity[0]*dt, pos[1]+velocity[1]*dt, pos[2]+velocity[2]*dt
        if self.space.clear(pos, step):
            return velocity
        # Retry the original leg *before* checking teammate separation.
        route = self.routes.get(id(drone))
        if route and route.points:
            # A lagging wing can start its descent while still above the roof.
            # Keep the horizontal component if cancelling the descent is enough.
            if velocity[2] < 0. and (velocity[0] or velocity[1]):
                if self.space.clear(pos, (*step[:2], pos[2])):
                    return [*velocity[:2], 0.]
            wp = route.points[route.index]

            def toward(point):
                scale = min(1/dt, drone.max_speed/max(1e-8, dist(pos, point)))
                if self.climb_rate and point[2] != pos[2]:
                    scale = min(scale, self.climb_rate/abs(point[2]-pos[2]))
                vel = [(y-x)*scale for x, y in zip(pos, point)]
                end = tuple(x+v*dt for x, v in zip(pos, vel))
                return vel if self.space.clear(pos, end) else None

            retry = toward(wp)
            if retry is not None:
                return retry
            # A lateral deviation can move the crest to an earlier cell.
            # Repair only the blocked leg and retain the remainder of the route.
            profile = self.space.over(pos, wp)
            if len(profile) > 2:
                retry = toward(profile[1])
                if retry is not None:
                    route.points = profile + route.points[route.index+1:]
                    route.index = 1
                    drone._cbs_path = route.points
                    self.rejoins += 1
                    return retry
        self.routes.pop(id(drone), None)
        self.stops += 1
        return [0., 0., 0.]

    def advance(self, drone, dt):
        """Consume the checked batch command or sweep an external movement."""
        checked = self.commands.pop(id(drone), None)
        pos = tuple(drone.position)
        if dt != self.dt or checked != (pos, tuple(drone.velocity)):
            drone.set_velocity(self._static_step(drone, pos, drone.velocity, dt))
        drone.update_position(dt)
