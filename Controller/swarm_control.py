"""Round-local formations for the game. Traffic still owns all movement."""
from dataclasses import dataclass
from math import atan2, cos, dist, hypot, pi, sin, tau


DODGE_COOLDOWN = 5.
DODGE_DURATION = 1.35
ECHO_DURATION = 2.


@dataclass
class Squad:
    members: list
    track: list
    origins: dict
    timeout: float
    leg: int = 1
    started: float | None = None
    arrived: float | None = None

    def guide(self, elapsed):
        """The same displacement and velocity are used by every slot."""
        if not self.track:
            return None
        while self.leg < len(self.track) and elapsed >= self.track[self.leg][0]:
            self.leg += 1
        if self.leg == len(self.track):
            return None
        t0, a = self.track[self.leg-1]
        t1, b = self.track[self.leg]
        velocity = tuple((y-x)/(t1-t0) for x, y in zip(a, b))
        offset = tuple(x+(elapsed-t0)*v for x, v in zip(a, velocity))
        return offset, velocity


class SwarmController:
    def __init__(self, config, space):
        options = config.get("formations", {})
        defense = config.get("defense", {})
        self.space = space
        self.size = max(1, int(options.get("squad_size", 1)))
        self.spacing = max(2*space.body_radius+1., float(options.get("spacing", 22.)))
        self.barrier = bool(options.get("barrier", False))
        self.reserve = min(1., max(0., float(options.get("reserve_fraction", .25))))
        self.radius = max(self.spacing, float(options.get("ring_radius", defense.get("patrol_radius", 120.))))
        self.intercept = max(0., float(defense.get("local_intercept_radius", 250.)))
        self.climb = float(config.get("path_planning", {}).get("climb_rate", 22.))
        self.fixed_share = min(self.reserve, max(0., float(options.get("fixed_fraction", 0.))))
        self.dodge = bool(options.get("dodge", False))
        self.anchors = set()
        self.screen = {}
        self.squads = {}
        self.serial = 0
        self.pending_since = None
        self.guards = set()
        self.locks = {}
        self.posts = {}

    def play_dodges(self, attackers, defenders, now, base):
        """Arcade sidestep. A short-lived afterimage keeps the old lock point."""
        if not self.dodge:
            return
        for defender in defenders:
            d = getattr(defender, "_assigned_target", None)
            if (d is None or d.drone_type not in ("AttackDrone", "TankDrone") or not d.is_alive()
                    or now-getattr(d, "_dodge_started", -DODGE_COOLDOWN) < DODGE_COOLDOWN
                    or dist(d.position, base) < 25.
                    or dist(d.position, defender.position) > 40.):
                continue
            d._dodge_started = now
            d._afterimage = tuple(d.position)
            angle = atan2(base[1]-d.position[1], base[0]-d.position[0])
            wing = getattr(d, "_wing", 0)
            side = (1 if wing > 0 else -1) if wing else -getattr(d, "_dodge_side", 1)
            d._dodge_side = side
            d._dodge_angle = angle
        for d in attackers:
            if getattr(d, "_afterimage", None) is None:
                continue
            age = now-d._dodge_started
            if age >= ECHO_DURATION:
                d._afterimage = d._dodge_velocity = None
                continue
            # A single smooth arc, then resume the normal flight command.
            if age < DODGE_DURATION:
                angle = d._dodge_angle+d._dodge_side*1.14*sin(pi*age/DODGE_DURATION)
                d._dodge_velocity = (d.max_speed*cos(angle), d.max_speed*sin(angle))
            else:
                d._dodge_velocity = None

    def _track(self, members):
        """Combine the roof profiles of all parallel lanes into one shared climb."""
        first, goal = members[0]
        dx, dy, dz = (b-a for a, b in zip(first.position, goal))
        span = hypot(dx, dy)
        if span < 1.:
            return []
        bends = []
        for d, end in members:
            if dist((d.position[0]+dx, d.position[1]+dy), end[:2]) > 1e-6:
                return []  # A clipped slot no longer follows the parallel lanes.
            lane = self.space.over(tuple(d.position), end)
            if not lane:
                return []
            bends.extend((dist(d.position[:2], p[:2])/span, p[2]-first.position[2])
                         for p in lane[1:-1])
        # A concave upper envelope clears every roof, including the outer wings.
        hull = [(0., 0.)]
        for t, z in [*sorted(bends), (1., dz)]:
            while len(hull) >= 2:
                a, h = hull[-2]
                b, k = hull[-1]
                if (k-h)*(t-b) > (z-k)*(b-a)+1e-7:
                    break
                hull.pop()
            hull.append((t, z))
        # Leave a little headroom for the slowest member to recover after launch.
        speed = max(1., .985*min(d.max_speed for d, _ in members))
        track = [(0., (0., 0., 0.))]
        for t, z in hull[1:]:
            end = (t*dx, t*dy, z)
            now, start = track[-1]
            duration = dist(start, end)/speed
            if self.climb > 0:
                duration = max(duration, abs(z-start[2])/self.climb)
            if duration > 1e-7:
                track.append((now+duration, end))
        return track

    def wait_for_wave(self, free, capacity, now):
        """Accumulate newly freed slots briefly, without blocking a partial wave."""
        if free <= 0 or free >= min(self.size, capacity) or now is None:
            self.pending_since = None
            return False
        if self.pending_since is None:
            self.pending_since = now
        if now-self.pending_since < 1.5:
            return True
        self.pending_since = None
        return False

    def form(self, drones, origin, base):
        """Spawn a V around a virtual centre. Losing its tip never stalls the wings."""
        x, y, z = origin
        span = hypot(base[0]-x, base[1]-y)
        if len(drones) < 2:
            return
        u, v = ((base[0]-x)/span, (base[1]-y)/span) if span else (0., 1.)
        # The leading slot is furthest into the map. Shift the entire V at
        # a corner, preserving spacing instead of clamping individual wings.
        slots = []
        for i in range(len(drones)):
            row = (i+1)//2
            side = (-1 if i % 2 else 1)*row*self.spacing
            lead = (len(drones)//2-row)*min(.85*self.spacing, .5*span/len(drones))
            slots.append((x+lead*u-side*v, y+lead*v+side*u))
        xs, ys = zip(*slots)
        dx = max(self.space.x0-min(xs), min(0., self.space.x1-max(xs)))
        dy = max(self.space.y0-min(ys), min(0., self.space.y1-max(ys)))
        # The short side of the ruins can start inside two patrol radii.
        run = span-min(max(75., 2.5*self.spacing), .5*span)
        members = []
        self.serial += 1
        starts = [self.space.project((sx+dx, sy+dy, z)) for sx, sy in slots]
        goals = [self.space.project((sx+dx+run*u, sy+dy+run*v, max(base[2]+40., z*.65)))
                 for sx, sy in slots]
        # Each end of the formation uses a common altitude above the highest slot.
        launch = max(p[2] for p in starts)
        level = max(g[2] for g in goals)
        for slot, (d, start, goal) in enumerate(zip(sorted(drones, key=lambda a: a.max_speed), starts, goals)):
            d.position[:] = *start[:2], launch
            d.velocity[:] = [0., 0., 0.]
            d._squad_id = self.serial
            d._wing = (slot+1)//2 * (-1 if slot % 2 else 1)
            members.append((d, (*goal[:2], level)))
        track = self._track(members)
        # When roofs exceed the ceiling, individual routes can take a detour.
        timeout = track[-1][0]+1. if track else 1.6*run/max(1., min(d.max_speed for d in drones))+2.
        origins = {d.name: tuple(d.position) for d in drones}
        if track:
            # Seed the normal fallback route once. A wing needn't run a separate
            # path search just to fly the shared profile it already has.
            for d, goal in members:
                start = origins[d.name]
                bends = [tuple(x+y for x, y in zip(start, delta)) for _, delta in track[1:-1]]
                d._slot_route = [start, *bends, goal]
        self.squads[self.serial] = Squad(members, track, origins, timeout)

    @staticmethod
    def _release(d):
        d._squad_id = None
        d._wing = 0
        d._slot_velocity = None
        d._slot_route = None

    def advance_squads(self, now):
        """Use shared progress for cruise speed and a single release for the whole V."""
        orders = {}
        for key, squad in list(self.squads.items()):
            if squad.started is None:
                squad.started = now
            elapsed = now-squad.started
            guide = squad.guide(elapsed)
            active, gaps = [], []
            for d, goal in squad.members:
                if not d.is_alive():
                    continue
                gap = dist(d.position, goal)
                if gap <= self.spacing and squad.arrived is None:
                    squad.arrived = now
                d._slot_velocity = None
                if guide is not None:
                    offset, speed = guide
                    origin = squad.origins[d.name]
                    error = [p+x-y for p, x, y in zip(origin, offset, d.position)]
                    # A detached member flies solo. Never drag the radar centre
                    # across the map or turn the entire V back to collect it.
                    if hypot(*error) >= 2*self.spacing:
                        self._release(d)
                        continue
                    d._slot_velocity = tuple(v+1.6*e for v, e in zip(speed, error))
                active.append((d, goal))
                gaps.append(gap)
            squad.members = active
            # Wait briefly for members climbing over a roof, never for a lost unit.
            if (len(gaps) < 2 or max(gaps) <= self.spacing
                    or (squad.arrived is not None and now-squad.arrived >= 1.)
                    or elapsed > squad.timeout):
                for d, _ in squad.members:
                    self._release(d)
                del self.squads[key]
                continue
            # Accommodate a lagging member without letting a blocked one stop the group.
            centre = min(max(gaps), sorted(gaps)[len(gaps)//2]+.65*self.spacing)
            cruise = min(d.max_speed for d, _ in squad.members)
            for (d, goal), gap in zip(squad.members, gaps):
                pace = cruise+.65*(gap-centre)
                orders[d.name] = goal, min(d.max_speed, max(.45*cruise, pace))
        return orders

    def _roster(self, defenders, base):
        names = {d.name for d in defenders}
        self.guards.intersection_update(names)
        self.anchors.intersection_update(names)
        count = min(max(0, len(names)-1), int(len(names)*self.reserve+.5))
        if len(self.guards) != count:
            ranked = sorted(defenders, key=lambda d: (d.name not in self.anchors, d.name not in self.guards,
                                                       dist(d.position, base), d.name))
            self.guards = {d.name for d in ranked[:count]}
        fixed = min(count, int(len(names)*self.fixed_share+.5))
        if len(self.anchors) != fixed or self.screen.keys() != self.anchors:
            candidates = [d for d in defenders if d.name in self.guards]
            candidates.sort(key=lambda d: (d.name not in self.anchors, d.name in self.locks, d.name))
            self.anchors = {d.name for d in candidates[:fixed]}
            self.screen = self._fill(candidates[:fixed], base,
                                     {k: p for k, p in self.screen.items() if k in self.anchors})
            self.posts.clear()

    def deploy(self, defenders, new, base):
        """Place only newly spawned sentries. Returning players fly back normally."""
        if not self.barrier or not self.fixed_share:
            return
        self._roster(defenders, base)
        for d in new:
            if d.name in self.screen:
                d._guard_post = self.screen[d.name]
                d.position[:] = d._guard_post
                d.velocity[:] = [0., 0., 0.]

    def dispatch(self, defenders, visible, base, previous):
        """Keep local chases stable and remove their participants from the auction."""
        self._roster(defenders, base)
        free = [d for d in defenders if d.name not in self.guards]
        guard = {d.name: d for d in defenders if d.name in self.guards}
        # A slightly larger exit radius prevents handoffs at the boundary.
        old = {target: name for name, target in self.locks.items() if name in guard}
        owners = {previous[d.name].name: d for d in free if previous.get(d.name) is not None}
        taken, pairs, nearby = set(), {}, []
        for a in visible:
            r = hypot(a.position[0]-base[0], a.position[1]-base[1])
            post = self.screen.get(old.get(a.name))
            if (a.name in old and r <= 1.1*self.intercept
                    and (post is None or dist(post, a.position) <= .45*self.radius)):
                name = old[a.name]
                pairs[name] = a
                taken.add(a.name)
                del guard[name]
            elif r <= self.intercept:
                nearby.append((r, a))
        for _, a in sorted(nearby, key=lambda p: (p[0], p[1].name)):
            if not guard:
                break
            # Sentries can leave only for a short chase in their own sector.
            d = min((g for g in guard.values() if g.name not in self.screen or
                     dist(self.screen[g.name], a.position) < .3*self.radius),
                    key=lambda g: dist(g.position, a.position), default=None)
            if d is None:
                continue
            gap = dist(d.position, a.position)
            owner = owners.get(a.name)
            if gap > self.intercept or (owner and dist(owner.position, a.position) <= gap+self.spacing):
                continue
            pairs[d.name] = a
            taken.add(a.name)
            del guard[d.name]
        self.locks = {name: a.name for name, a in pairs.items()}
        return free, [a for a in visible if a.name not in taken], pairs

    def cover(self, idle, base):
        """Hold occupied posts. New arrivals fill the largest uncovered arcs."""
        names = {d.name for d in idle}
        if self.posts.keys() == names:
            return self.posts
        occupied = {n: p for n, p in self.posts.items() if n in names}
        occupied.update(self.screen)
        posts = self._fill(idle, base, occupied)
        self.posts = {k: p for k, p in posts.items() if k in names}
        return self.posts

    def _fill(self, idle, base, occupied):
        arrivals = [d for d in idle if d.name not in occupied]
        if not arrivals:
            return occupied

        def bearing(p):
            return atan2(p[1]-base[1], p[0]-base[0])

        angles = sorted(bearing(p) for p in occupied.values())
        if not angles:
            arrivals.sort(key=lambda d: bearing(d.position))
            step = tau/len(arrivals)
            errors = [bearing(d.position)-i*step for i, d in enumerate(arrivals)]
            phase = atan2(sum(map(sin, errors)), sum(map(cos, errors)))
            slots = [(d, phase+i*step) for i, d in enumerate(arrivals)]
        else:
            slots = []
            while arrivals:
                gaps = zip(angles, angles[1:]+[angles[0]+tau])
                left, right = max(gaps, key=lambda pair: pair[1]-pair[0])
                a = (left+right)*.5
                d = max(arrivals, key=lambda item: cos(bearing(item.position)-a))
                arrivals.remove(d)
                slots.append((d, a))
                angles.append(atan2(sin(a), cos(a)))
                angles.sort()
        for d, a in slots:
            u, v = self.radius*cos(a), self.radius*sin(a)
            occupied[d.name] = self.space.project((base[0]+u, base[1]+v, base[2]+55.))
        return occupied
