"""Local camera selection. No changes to simulation objects or planning state."""
from dataclasses import dataclass
from math import atan2, ceil, cos, exp, radians, sin

import numpy as np


@dataclass
class Observer:
    name: str | None = None
    distance: float = 150.
    azimuth: float = radians(-68)
    pitch: float = radians(41)
    _lift: float = 0.

    def select(self, name):
        self.name = name
        self._lift = 0.

    def cycle(self, drones, direction=1):
        """Keep members together. A missing contact stays selected until explicitly changed."""
        active = [d for d in drones if not d.destroyed]
        active.sort(key=lambda d: (getattr(d, "_squad_id", None) is None,
                                   getattr(d, "_squad_id", None) or 0,
                                   abs(getattr(d, "_wing", 0))))
        names = [d.name for d in active]
        if names:
            index = names.index(self.name)+direction if self.name in names else 0
            self.select(names[index % len(names)])

    def orbit(self, dx, dy):
        self.azimuth -= radians(dx*.35)
        self.pitch = min(radians(82), max(radians(12), self.pitch+radians(dy*.3)))

    def zoom(self, steps):
        self.distance = min(540., max(55., self.distance*exp(-.14*min(8., max(-8., steps)))))

    def pose(self, drones, grid=None, *, snap=False):
        drone = next((d for d in drones if d.name == self.name and not d.destroyed), None)
        if drone is None:
            return None
        center = np.asarray(drone.position, np.float32)
        dx, dy = cos(self.azimuth), sin(self.azimuth)
        # Look over roofs along the camera ray. The camera can move immediately
        # up to clear an obstruction and eases down once the view is open.
        pitch = self.pitch
        if grid is not None:
            roofs = getattr(grid, "surface_heights", None)
            if roofs is None:
                roofs = grid.obstacle_height
            x, y, z = drone.position
            step = grid.cell_size*.5
            for k in range(1, ceil(self.distance*cos(pitch)/step)):
                along = step*k
                if along > self.distance*cos(pitch):
                    break
                u, v = x+along*dx, y+along*dy
                if not (grid.min_x <= u <= grid.max_x and grid.min_y <= v <= grid.max_y):
                    break
                roof = float(roofs[grid.world_to_grid(u, v)])+3.
                if roof > z:
                    pitch = max(pitch, atan2(roof-z, along))
        pitch = min(pitch, radians(86))
        self._lift = pitch if snap else max(pitch, self._lift+.12*(pitch-self._lift))
        reach = self.distance*cos(self._lift)
        eye = center + np.array([dx*reach, dy*reach, self.distance*sin(self._lift)], np.float32)
        return center, eye, np.array([0., 0., 1.], np.float32)

    @staticmethod
    def pick(drones, camera, width, height, x, y, radius):
        """Find the closest projected centre within a small screen-space tolerance."""
        active = [d for d in drones if not d.destroyed]
        if not active or not width or not height:
            return None
        clips = camera.get_projection_matrix() @ camera.get_view_matrix()
        points = np.array([(*d.position, 1.) for d in active]) @ clips.T
        front = points[:, 3] > 1e-5
        if not front.any():
            return None
        ndc = points[:, :2] / np.maximum(points[:, 3:4], 1e-5)
        dist2 = ((1+ndc[:, 0])*(width/2)-x)**2 + ((1-ndc[:, 1])*(height/2)-y)**2
        dist2[~front] = np.inf
        i = int(dist2.argmin())
        return active[i].name if dist2[i] <= radius**2 else None
