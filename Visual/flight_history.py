"""Bounded in-memory snapshots for the flight replay. Never retain live drones."""
from collections import deque
from math import hypot, isfinite
from time import monotonic
from typing import NamedTuple

from drones.base_drone import BaseDrone


class Sample(NamedTuple):
    name: str
    kind: str
    position: tuple
    velocity: tuple
    route: tuple
    target: str | None
    squad: int | None
    wing: int
    post: tuple | None
    echo: tuple | None
    yaw: float
    health: float
    battery: float


class RadarState(NamedTuple):
    name: str
    position: tuple
    active: bool

    def is_alive(self):
        return self.active


class Frame(NamedTuple):
    samples: tuple
    health: float
    elapsed: float
    radars: tuple
    effects: tuple
    event: str | None


class Timeline(NamedTuple):
    cursor: int
    last: int
    fps: float
    playing: bool
    rate: float
    markers: tuple


def _point(value):
    return None if value is None else tuple(value)


class FlightHistory:
    def __init__(self, fps, seconds):
        self.fps = float(fps)
        if not isfinite(self.fps) or self.fps <= 0:
            raise ValueError("Replay requires a positive frame rate")
        self.frames = deque(maxlen=max(0, round(fps*seconds)))
        self.cursor = None
        self.playing = False
        self.rate = 1.
        self._started = None
        self._markers = None

    @property
    def frame(self):
        return None if self.cursor is None else self.frames[self.cursor]

    def timeline(self):
        if self.cursor is None:
            return None
        if self._markers is None:
            self._markers = tuple((i, f.event) for i, f in enumerate(self.frames) if f.event)
        return Timeline(self.cursor, len(self.frames)-1, self.fps, self.playing, self.rate, self._markers)

    def capture(self, drones, health, *, elapsed=None, radars=(), effects=(), yaw=None):
        if not self.frames.maxlen or self.cursor is not None:
            return
        previous = self.frames[-1] if self.frames else None
        if elapsed is None:
            elapsed = (previous.elapsed if previous else 0.) + 1/self.fps
        poses = yaw or {}
        samples = tuple(
            Sample(d.name, d.drone_type, tuple(d.position), tuple(d.velocity),
                   tuple(tuple(p) for p in (getattr(d, "_cbs_path", None) or ())),
                   getattr(getattr(d, "_assigned_target", None), "name", None),
                   getattr(d, "_squad_id", None), getattr(d, "_wing", 0), _point(getattr(d, "_guard_post", None)),
                   _point(getattr(d, "_afterimage", None)), poses.get(f"drone_{d.name}", 0.),
                   getattr(d, "health", 0.), getattr(d, "battery", 0.))
            for d in drones if not d.destroyed
        )
        sites = tuple(RadarState(str(r.name), tuple(r.position), r.is_alive()) for r in radars)
        effects = tuple(effects)
        event = None
        if previous:
            if health < previous.health:
                event = "base"
            elif sum(r.active for r in sites) < sum(r.active for r in previous.radars):
                event = "radar"
            elif len(samples) < len(previous.samples) or any(e.start == elapsed for e in effects):
                event = "loss"
        self.frames.append(Frame(samples, health, elapsed, sites, effects, event))
        self._markers = None

    def select(self, index, play=False):
        if not self.frames:
            raise ValueError("No flight history yet")
        last = len(self.frames)-1
        self.cursor = min(last, max(0, int(index)))
        self.playing = play and self.cursor < last
        self._started = None

    def seek(self, seconds, play):
        if not isfinite(seconds):
            raise ValueError("Expected a finite time")
        self.select(len(self.frames)-1-round(seconds*self.fps), play)

    def step(self, direction):
        pos = self.cursor if self.cursor is not None else len(self.frames)-1
        self.select(pos+direction)

    def toggle(self):
        if self.cursor is None:
            self.seek(5., True)
        elif self.playing:
            self.select(self.cursor)
        else:
            self.select(0 if self.cursor == len(self.frames)-1 else self.cursor, True)

    def change_rate(self):
        self.rate = {1.: 2., 2.: .5, .5: 1.}[self.rate]
        self._started = None

    def tick(self, now=None):
        """Advance on a monotonic clock, independent of the GUI polling rate."""
        if not self.playing:
            return False
        now = monotonic() if now is None else now
        if self._started is None:
            self._started = (now, self.cursor)
            return False
        start, origin = self._started
        frame = origin + int(max(0., now-start)*self.fps*self.rate + 1e-8)
        if frame <= self.cursor:
            return False
        self.cursor = min(frame, len(self.frames)-1)
        if self.cursor == len(self.frames)-1:
            self.playing = False
        return True

    def read(self, trails):
        samples, health = self.frame.samples, self.frame.health
        fleet = {s.name: BaseDrone(s.name, s.kind, list(s.position), list(s.velocity)) for s in samples}
        for s in samples:
            drone = fleet[s.name]
            drone._recorded_yaw = s.yaw
            drone.health, drone.battery = s.health, s.battery
            drone._cbs_path = s.route
            drone._assigned_target = fleet.get(s.target)
            drone._squad_id = s.squad
            drone._wing = s.wing
            drone._guard_post = s.post
            drone._afterimage = s.echo
        if trails:
            for k in range(max(0, self.cursor-39), self.cursor+1):
                for s in self.frames[k].samples:
                    if s.name in fleet:
                        fleet[s.name].trail.append(s.position)
        return list(fleet.values()), health

    def trace(self, name, seconds=5.):
        """Sample the selected aircraft up to the displayed frame, never beyond it."""
        if not name or not self.frames:
            return ()
        end = self.cursor if self.cursor is not None else len(self.frames)-1
        stride = max(1, round(self.fps/12))
        start = max(0, end-round(seconds*self.fps))
        points = []
        for index in range(end, start-1, -stride):
            sample = next((s for s in self.frames[index].samples if s.name == name), None)
            if sample is None:
                break
            points.append(((index-end)/self.fps, sample.position[2], hypot(*sample.velocity)))
        return tuple(reversed(points))

    def live(self):
        self.cursor = None
        self.playing = False
        self._started = None
