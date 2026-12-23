"""Height-field navigation. Positions and path lengths are in world metres."""
from math import ceil, dist, floor, inf
from time import perf_counter
from types import SimpleNamespace

import numpy as np

from algorithms.cbs_pathplan import _a_star_cells


def length(points):
    return sum(map(dist, points, points[1:]))


class Airspace:
    """One immutable floor snapshot per scene. A column is solid up to its roof."""

    def __init__(self, grid, surface=None, minimum=5., clearance=5., ceiling=350.):
        self.grid = grid
        self.minimum = float(minimum)
        self.ceiling = float(ceiling)
        self.cell = float(grid.cell_size)
        self.x0, self.y0 = grid.min_x, grid.min_y
        self.x1, self.y1 = grid.max_x, grid.max_y
        self.width, self.height = grid.width, grid.height
        roofs = np.where(grid.obstacle_grid, grid.obstacle_height + clearance, minimum)
        self.floors = np.maximum(minimum, roofs)
        # Terrain and obstacle grids have different origins. Include every
        # overlapping terrain cell, not just the sample at the column centre.
        if surface is not None and surface.valid:
            for i, j in np.argwhere(surface.max_z > 0):
                x = surface.min_x + i * surface.cell
                y = surface.min_y + j * surface.cell
                a = max(0, floor((x - self.x0) / self.cell))
                b = max(0, floor((y - self.y0) / self.cell))
                c = floor((x + surface.cell - self.x0 - 1e-8) / self.cell)
                d = floor((y + surface.cell - self.y0 - 1e-8) / self.cell)
                if a <= c and b <= d:
                    patch = self.floors[a:c+1, b:d+1]
                    np.maximum(patch, surface.max_z[i, j] + clearance, out=patch)
        self.rows = self.floors.tolist()
        self.layers = {}

    def project(self, point):
        x = min(self.x1, max(self.x0, float(point[0])))
        y = min(self.y1, max(self.y0, float(point[1])))
        i, j = self.grid.world_to_grid(x, y)
        return x, y, max(self.rows[i][j], min(float(point[2]), self.ceiling))

    def spans(self, a, b):
        """DDA supercover. Yield entry/exit fractions and floor, including corner touches."""
        x, y = (a[0]-self.x0)/self.cell, (a[1]-self.y0)/self.cell
        dx, dy = (b[0]-a[0])/self.cell, (b[1]-a[1])/self.cell
        i, j = floor(x), floor(y)
        sx, sy = (1 if dx > 0 else -1), (1 if dy > 0 else -1)
        tx = (i + (dx > 0) - x) / dx if dx else inf
        ty = (j + (dy > 0) - y) / dy if dy else inf
        ux, uy = (abs(1/dx) if dx else inf), (abs(1/dy) if dy else inf)
        t = 0.
        while 0 <= i < self.width and 0 <= j < self.height:
            stop = min(tx, ty, 1.)
            yield t, stop, self.rows[i][j]
            if stop >= 1. - 1e-12:
                return
            if abs(tx - ty) < 1e-12:
                yield stop, stop, max(self.rows[i+sx][j], self.rows[i][j+sy])
                i, j = i+sx, j+sy
                tx, ty = tx+ux, ty+uy
            elif tx < ty:
                i, tx = i+sx, tx+ux
            else:
                j, ty = j+sy, ty+uy
            t = stop

    def clear(self, a, b):
        if not (self.x0 <= a[0] <= self.x1 and self.y0 <= a[1] <= self.y1
                and self.minimum-1e-7 <= a[2] <= self.ceiling):
            return False
        if not (self.x0 <= b[0] <= self.x1 and self.y0 <= b[1] <= self.y1
                and self.minimum-1e-7 <= b[2] <= self.ceiling):
            return False
        i, j = self.grid.world_to_grid(*b[:2])
        if b[2]+1e-7 < self.rows[i][j]:
            return False
        dz = b[2]-a[2]
        for lo, hi, z in self.spans(a, b):
            if a[2] + dz*(lo if dz >= 0 else hi) + 1e-7 < z:
                return False
        return True

    def over(self, a, b):
        """Taut upper envelope in the vertical plane through a and b."""
        if max(a[2], b[2]) > self.ceiling:
            return []
        hull = [(0., a[2])]
        dz = b[2] - a[2]

        def push(t, z):
            if t == hull[-1][0] and z <= hull[-1][1] and t != 1.:
                return
            while len(hull) > 1:
                u, h = hull[-2]
                v, k = hull[-1]
                if (k-h)*(t-v) > (z-k)*(v-u) + 1e-9:
                    break
                hull.pop()
            hull.append((t, z))

        for lo, hi, z in self.spans(a, b):
            if z > self.ceiling:
                return []
            if z > a[2]+dz*(lo if dz >= 0 else hi)+1e-7:
                # Small vertical allowance for continuous tracking near a crest.
                top = min(z+0.6, self.ceiling)
                push(lo, top)
                push(hi, top)
        push(1., b[2])
        return [a] + [(a[0]+t*(b[0]-a[0]), a[1]+t*(b[1]-a[1]), z)
                      for t, z in hull[1:-1]] + [b]

    def route(self, start, goal, deadline):
        """Compare the direct vertical profile with a string-pulled horizontal detour."""
        a, b = self.project(start), self.project(goal)
        if max(a[2], b[2]) > self.ceiling:
            return []
        best = self.over(a, b)
        if len(best) == 2 or (best and length(best) <= dist(a, b)*1.015):
            return best
        # Intermediate layers allow flight above low roofs and around high
        # ones. Only use them to find XY corridors, then solve Z independently.
        low = max(self.minimum, min(a[2], b[2]) // 5 * 5)
        peak = max((q[2] for q in best), default=self.ceiling)
        middle = min(self.ceiling, ceil(max(a[2], b[2], peak*.45)/5)*5)
        for level in dict.fromkeys((middle, low)):
            if perf_counter() >= deadline:
                break
            candidate = self._detour(a, b, level, deadline)
            if candidate and (not best or length(candidate) < length(best)):
                best = candidate
                if length(best) < dist(a, b)*1.015:
                    break
        return best

    def _detour(self, a, b, level, deadline):
        remaining = deadline - perf_counter()
        if level not in self.layers:
            self.layers[level] = SimpleNamespace(width=self.width, height=self.height,
                                                  _occ_flat=(self.floors > level).tobytes())
        start_cell, end_cell = self.grid.world_to_grid(*a[:2]), self.grid.world_to_grid(*b[:2])
        layer = self.layers[level]
        if layer._occ_flat[start_cell[0]*self.height+start_cell[1]]:
            return []
        cells = _a_star_cells(start_cell, end_cell, layer, remaining, metric=True)
        if not cells or len(cells) < 3:
            return []
        # Pull the string using actual world coordinates; never trust a shortcut
        # solely on the basis of its projected grid endpoints.
        via = [(*a[:2], level)]
        for i, j in cells[1:-1]:
            x, y = self.grid.grid_to_world(i, j)
            if x <= self.x1 and y <= self.y1:
                via.append((x, y, level))
        via.append((*b[:2], level))
        result = [via[0]]
        i = 0
        while i < len(via)-1:
            j = len(via)-1
            while j > i+1 and not self.clear(via[i], via[j]):
                if perf_counter() >= deadline:
                    return []
                j -= 1
            if not self.clear(via[i], via[j]):
                return []
            result.append(via[j])
            i = j
        # Start with a linear height profile. Lift each leg over intermediate
        # roofs, then remove redundant bends whenever the direct chord is clear.
        total = sum(dist(p[:2], q[:2]) for p, q in zip(result, result[1:]))
        travelled = 0.
        path = [a]
        for idx, (prev, point) in enumerate(zip(result, result[1:]), 1):
            travelled += dist(prev[:2], point[:2])
            z = a[2]+(b[2]-a[2])*travelled/max(total, 1e-9)
            end = b if idx == len(result)-1 else self.project((*point[:2], z))
            leg = self.over(path[-1], end)
            if not leg:
                return []
            for wp in leg[1:]:
                while len(path) >= 2 and self.clear(path[-2], wp):
                    path.pop()
                path.append(wp)
        return path
