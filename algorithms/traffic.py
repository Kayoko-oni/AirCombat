"""Rolling-horizon flight control for the simulator. No per-drone map copies."""
from dataclasses import dataclass
from math import dist
from time import perf_counter

import numpy as np

from algorithms.cbs_pathplan import cbs_velocity_window, reserve_velocity_window


@dataclass
class Route:
    points: list
    goal: tuple
    updated: float
    index: int = 1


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


def steer_traffic(positions, velocities, teams, separation, horizon, space, caps,
                  budget=.0015, stats=None, goals=None):
    """Resolve predicted same-team conflicts within a shared wall-clock budget."""
    if len(positions) < 2 or separation <= 0:
        return
    i, j = _nearby_pairs(positions, teams, separation + 2*horizon*caps.max())
    if not len(i):
        return
    p = positions[i] - positions[j]
    v = velocities[i] - velocities[j]
    t = np.clip(-np.einsum('ij,ij->i', p, v) /
                np.maximum(1e-8, np.einsum('ij,ij->i', v, v)), 0., horizon)
    closest = p + t[:, None]*v
    distance = np.linalg.norm(closest, axis=1)
    near = distance < separation
    if not near.any():
        return
    # Split the predicted conflict graph, processing imminent encounters first.
    deadline = perf_counter() + budget
    neighbours = {}
    pairs = np.flatnonzero(near)
    for k in pairs[np.argsort(t[pairs], kind="stable")]:
        a, b = int(i[k]), int(j[k])
        neighbours.setdefault(a, set()).add(b)
        neighbours.setdefault(b, set()).add(a)
    solved = np.zeros(len(positions), dtype=bool)
    while neighbours and perf_counter() < deadline:
        stack = [next(iter(neighbours))]
        group = set()
        while stack:
            item = stack.pop()
            if item not in group:
                group.add(item)
                stack.extend(neighbours.pop(item))
        ids = sorted(group)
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

    Stop both parties to each remaining unsafe step. A stop can affect a third
    aircraft, so repeat until no new stop is required. Only velocities go to zero.
    """
    if separation <= 0 or len(pos) < 2:
        return 0
    i, j = _nearby_pairs(pos, teams, separation+2*dt*caps.max())
    if not len(i):
        return 0
    p = pos[i]-pos[j]
    limit = np.minimum(np.einsum("ij,ij->i", p, p), separation**2) - 1e-9
    stopped = 0
    while True:
        v = speed[i]-speed[j]
        t = np.clip(-np.einsum("ij,ij->i", p, v) /
                    np.maximum(1e-12, np.einsum("ij,ij->i", v, v)), 0., dt)
        delta = p+t[:, None]*v
        unsafe = np.einsum("ij,ij->i", delta, delta) < limit
        if not unsafe.any():
            return stopped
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
        self.commands = {}
        self.blend = min(1., dt/max(dt, config.get("smoothing_seconds", .12)))
        self.turn_step = np.deg2rad(max(0., config.get("turn_rate_deg", 0.)))*dt
        self.accel_step = max(0., config.get("acceleration", 0.))*dt
        self.climb_rate = max(0., config.get("climb_rate", 0.))
        self.routes = {}
        self.requests = []
        self.tracks = {}
        self.plans = 0
        self.deferred = 0
        self.stops = 0

    def stats(self):
        return dict(plans=self.plans, deferred=self.deferred, stops=self.stops, rejoins=self.rejoins,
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

    def request(self, drone, goal, team, target=None):
        self.requests.append((drone, tuple(goal[:3]), team, target))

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

    def _settle(self, velocity, teams, goals, terminal, drift, distance, caps):
        """Queue at occupied stationary endpoints instead of repeatedly swapping sides."""
        r = self.separation
        if r <= 0:
            return
        local = np.flatnonzero(terminal & (distance < 2*r))
        if len(local) < 2:
            return
        owners = []
        for i in local[np.argsort(distance[local], kind="stable")]:
            if drift[i] @ drift[i] > 1.:
                continue
            if any(teams[i] == teams[j] and dist(goals[i], goals[j]) < r for j in owners):
                velocity[i] = 0.
                caps[i] = 0.
            else:
                owners.append(i)
                if distance[i] < .15:
                    velocity[i] = 0.
                    caps[i] = 0.

    def _waypoint(self, pos, route, goal, speed):
        points = route.points
        if not points:
            return pos
        k = route.index
        # Once a shortcut passes a bend, never steer back to that old bend.
        # Near a crest, proximity alone does not authorize skipping the climb.
        radius = max(2., speed*.38)
        while k+1 < len(points) and dist(pos, points[k]) < radius:
            if not self.space.clear(pos, points[k+1]):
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

    def step(self, now):
        self.commands.clear()
        batch, self.requests = self.requests, []
        if not batch:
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
            if team == 1:
                # Sample the live endpoint independently of the expensive route refresh.
                end = goals[-1]
                previous = self.tracks.get(key)
                tracks[key] = (target, end, now)
                changed = previous is None or previous[0] is not target or now < previous[2]
                if not changed:
                    elapsed = now-previous[2]
                    travel = dist(previous[1], end)
                    if 0 < elapsed <= 2*self.dt and travel <= elapsed*drone.max_speed*1.25:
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
            path = space.route(positions[idx], goals[idx], start+allowance)
            self.plans += 1
            self.routes[id(drone)] = Route(path, goals[idx], now)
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
        desired = delta * np.minimum(gain, caps/np.maximum(distance, 1e-9))[:, None]
        # Near a moving endpoint damp relative motion, not world velocity.
        # For constant target velocity the uncapped error becomes (1-gain*dt)*error.
        pursuit = np.asarray(tracking)
        relative = delta*gain[:, None] + drift
        near = pursuit & (distance <= (caps + np.linalg.norm(drift, axis=1))/gain)
        desired[near] = relative[near]
        prev = np.asarray([d.velocity for d, _, _, _ in batch], dtype=float)
        # Discard momentum pointing away from a newly selected endpoint.
        moving_away = pursuit & (np.einsum("ij,ij->i", prev, delta) < 0.)
        prev[moving_away] = 0.
        velocity = prev + self.blend*(desired-prev)
        # Brake near endpoints, even when the previous command was at full speed.
        close = (distance < caps*self.dt*2) | (final & (distance < .15*caps))
        close |= near
        # Preserve room for a local sidestep and immediate recovery from a hold.
        self._cruise(prev, velocity, (distance > caps*self.horizon) & ~close)
        velocity[close] = desired[close]
        velocity *= np.minimum(1., caps/np.maximum(np.linalg.norm(velocity, axis=1), 1e-9))[:, None]
        teams = np.asarray(teams)
        self._settle(velocity, teams, goals, np.asarray([a == b for a, b in zip(aims, goals)]),
                     drift, distance, caps)
        steer_traffic(pos, velocity, teams, self.separation, self.horizon, space, caps,
                      self.conflict_budget, self, goals)
        velocity *= np.minimum(1., caps/np.maximum(np.linalg.norm(velocity, axis=1), 1e-9))[:, None]
        for i, (drone, _, _, _) in enumerate(batch):
            velocity[i] = self._static_step(drone, positions[i], velocity[i].tolist(), self.dt)
        self.holds += _guard_steps(pos, velocity, teams, caps, self.dt, self.separation)
        for i, (drone, _, _, _) in enumerate(batch):
            drone.set_velocity(velocity[i].tolist())
            self.commands[id(drone)] = (positions[i], tuple(drone.velocity))

    def _static_step(self, drone, pos, velocity, dt):
        if self.climb_rate and abs(velocity[2]) > self.climb_rate:
            factor = self.climb_rate/abs(velocity[2])
            velocity = [v*factor for v in velocity]
        step = tuple(x+v*dt for x, v in zip(pos, velocity))
        if self.space.clear(pos, step):
            return velocity
        # Retry the original leg *before* checking teammate separation.
        route = self.routes.get(id(drone))
        if route and route.points:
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
