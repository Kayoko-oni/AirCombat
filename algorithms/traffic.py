"""Rolling-horizon flight control for the simulator. No per-drone map copies."""
from dataclasses import dataclass
from math import dist
from time import perf_counter

import numpy as np

from algorithms.cbs_pathplan import cbs_velocity_window


@dataclass
class Route:
    points: list
    goal: tuple
    updated: float
    index: int = 1


def steer_traffic(positions, velocities, teams, separation, horizon, space, caps):
    """Predict closest approach along continuous velocity segments within each team.

    Apply equal and opposite corrections. This is local steering, not a certificate
    of joint feasibility. Stationary neighbours and head-on encounters are included.
    """
    if len(positions) < 2 or separation <= 0:
        return
    # Sort on X, then prune pairs outside the reachable strip.
    order = positions[:, 0].argsort(kind="stable")
    xs = positions[order, 0]
    reach = separation + 2*horizon*np.linalg.norm(velocities, axis=1).max()
    counts = np.searchsorted(xs, xs+reach, side="right") - np.arange(1, len(xs)+1)
    left = np.repeat(np.arange(len(xs)), counts)
    right = np.arange(len(left)) + left + 1 - np.repeat(counts.cumsum()-counts, counts)
    i, j = order[left], order[right]
    mask = ((teams[i] == teams[j]) & (abs(positions[i, 1]-positions[j, 1]) < reach)
            & (abs(positions[i, 2]-positions[j, 2]) < reach))
    i, j = i[mask], j[mask]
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
    # Split the predicted conflict graph. Only small groups with initially
    # separated starts can be resolved by changing velocities alone.
    deadline = perf_counter() + .0015
    neighbours = {}
    for a, b in zip(i[near].tolist(), j[near].tolist()):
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
        if len(group) > 5:
            continue
        ids = sorted(group)
        xyz = positions[ids].tolist()
        if any(dist(x, y) < separation for k, x in enumerate(xyz) for y in xyz[:k]):
            continue
        result = cbs_velocity_window(xyz, velocities[ids].tolist(), caps[ids].tolist(),
                                     space, separation, horizon, deadline)
        if result is not None:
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


class Traffic:
    def __init__(self, space, dt, config):
        self.space = space
        self.dt = dt
        self.budget = max(.0001, config.get("frame_budget_ms", 6.)/1000)
        self.per_route = max(.0001, config.get("route_budget_ms", 1.5)/1000)
        self.cooldown = max(dt, config.get("refresh_seconds", .45))
        self.separation = max(0., config.get("separation", 4.))
        self.blend = min(1., dt/max(dt, config.get("smoothing_seconds", .12)))
        self.routes = {}
        self.requests = []
        self.tracks = {}
        self.plans = 0
        self.deferred = 0
        self.stops = 0

    def request(self, drone, goal, team, target=None):
        self.requests.append((drone, tuple(goal[:3]), team, target))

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
            path = space.route(positions[idx], goals[idx], min(deadline, start+self.per_route))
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
        velocity[close] = desired[close]
        velocity *= np.minimum(1., caps/np.maximum(np.linalg.norm(velocity, axis=1), 1e-9))[:, None]
        steer_traffic(pos, velocity, np.asarray(teams), self.separation, .65, space, caps)
        velocity *= np.minimum(1., caps/np.maximum(np.linalg.norm(velocity, axis=1), 1e-9))[:, None]
        for i, (drone, _, _, _) in enumerate(batch):
            drone.set_velocity(velocity[i].tolist())

    def advance(self, drone, dt):
        """Sweep the actual step, including any smoothing or separation correction."""
        pos = tuple(drone.position)
        step = tuple(x+v*dt for x, v in zip(pos, drone.velocity))
        if not self.space.clear(pos, step):
            # A smoothed command may cut a corner. Retry along the original route.
            route = self.routes.get(id(drone))
            ok = False
            if route and route.points:
                wp = route.points[route.index]
                scale = min(1/dt, drone.max_speed/max(1e-8, dist(pos, wp)))
                vel = [(y-x)*scale for x, y in zip(pos, wp)]
                step = tuple(x+v*dt for x, v in zip(pos, vel))
                if self.space.clear(pos, step):
                    drone.set_velocity(vel)
                    ok = True
            if not ok:
                drone.set_velocity([0., 0., 0.])
                self.routes.pop(id(drone), None)
                self.stops += 1
        drone.update_position(dt)
