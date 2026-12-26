"""Reusable presentation instances for the layered explosion asset.

One immutable event records what happened in the simulation. A small pool per
layer owns only renderer slots, so seeking back or pausing needs no wall clock.
"""
from typing import NamedTuple

import numpy as np


class Explosion(NamedTuple):
    start: float
    position: tuple


class ExplosionPool:
    """Allocate only visible layers and retain a bounded number of hidden slots."""

    # The full asset has 12 textured meshes. Bulk-spawning all 12 and scaling
    # inactive ones to zero stalls the frame and creates singular transforms.
    SPARES = 4

    def __init__(self, frames, material, interval):
        self.frames = frames
        self.material = material
        self.interval = interval
        self.slots = [[] for _ in frames]

    def draw(self, view, events, now):
        transform = np.eye(4)
        for layer, (mesh, slots) in enumerate(zip(self.frames, self.slots)):
            used = 0
            for event in events:
                age = now - event.start
                scale = 1. if layer == 0 else min(1., age / self.interval - layer)
                if age < 0 or scale <= 1e-6:
                    continue
                key = f"effect_{layer}_{used}"
                pose = event.position, scale
                if used == len(slots):
                    view._add_moving_geometry(key, mesh, self.material)
                    slots.append(None)
                elif slots[used] is None:
                    view.scene.show_geometry(key, True)
                if slots[used] != pose:
                    transform[0, 0] = transform[1, 1] = transform[2, 2] = scale
                    transform[:3, 3] = event.position
                    view.scene.set_geometry_transform(key, transform)
                    slots[used] = pose
                used += 1

            # Keep the common case warm without holding a peak-sized pool forever.
            while len(slots) > max(used, self.SPARES):
                slots.pop()
                view.scene.remove_geometry(f"effect_{layer}_{len(slots)}")
            for i in range(used, len(slots)):
                if slots[i] is None:
                    break
                view.scene.show_geometry(f"effect_{layer}_{i}", False)
                slots[i] = None
