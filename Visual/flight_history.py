"""Bounded in-memory snapshots for the flight replay. Never retain live drones."""
from collections import deque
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


class FlightHistory:
    def __init__(self, fps, seconds):
        self.fps = fps
        self.frames = deque(maxlen=max(0, round(fps*seconds)))
        self.cursor = None
        self.playing = False

    def capture(self, drones, health):
        if not self.frames.maxlen or self.cursor is not None:
            return
        samples = tuple(
            Sample(d.name, d.drone_type, tuple(d.position), tuple(d.velocity),
                   tuple(tuple(p) for p in (getattr(d, "_cbs_path", None) or ())),
                   getattr(getattr(d, "_assigned_target", None), "name", None),
                   getattr(d, "_squad_id", None), getattr(d, "_wing", 0), getattr(d, "_guard_post", None),
                   getattr(d, "_afterimage", None))
            for d in drones if not d.destroyed
        )
        self.frames.append((samples, health))

    def seek(self, seconds, play):
        if not self.frames:
            raise ValueError("No flight history yet")
        self.cursor = max(0, len(self.frames)-1-max(0, round(seconds*self.fps)))
        self.playing = play

    def read(self, trails):
        samples, health = self.frames[self.cursor]
        fleet = {s.name: BaseDrone(s.name, s.kind, list(s.position), list(s.velocity)) for s in samples}
        for s in samples:
            drone = fleet[s.name]
            drone._cbs_path = s.route
            drone._assigned_target = fleet.get(s.target)
            drone._squad_id = s.squad
            drone._wing = s.wing
            drone._guard_post = s.post
            drone._afterimage = s.echo
        if trails:
            for k in range(max(0, self.cursor-39), self.cursor+1):
                for s in self.frames[k][0]:
                    if s.name in fleet:
                        fleet[s.name].trail.append(s.position)
        return list(fleet.values()), health

    def live(self):
        self.cursor = None
        self.playing = False
