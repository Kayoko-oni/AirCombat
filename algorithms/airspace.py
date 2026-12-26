"""Height-field navigation. Positions and path lengths are in world metres."""
from math import ceil, dist, floor, inf, isfinite
from time import perf_counter
from types import SimpleNamespace

import numpy as np

from algorithms.cbs_pathplan import _a_star_cells


def length(points):
    return sum(map(dist, points, points[1:]))


def _expand(field, cell, radius, *, underside=False):
    """Extremum over all cells a circular footprint can touch anywhere in a cell.

    Use the shortest distance between the two squares, not centre distance.
    Compute once for the fleet, outside the per-frame sweep.
    """
    if not radius:
        return field
    combine = np.minimum if underside else np.maximum
    out = field.copy()
    w, h = field.shape
    steps = floor(radius/cell)+1
    for x in range(-min(w-1, steps), min(w-1, steps)+1):
        for y in range(-min(h-1, steps), min(h-1, steps)+1):
            if not (x or y) or max(0, abs(x)-1)**2 + max(0, abs(y)-1)**2 > (radius/cell)**2:
                continue
            target = out[max(0, x):min(w, w+x), max(0, y):min(h, h+y)]
            source = field[max(0, -x):min(w, w-x), max(0, -y):min(h, h-y)]
            combine(target, source, out=target)
    return out


class Airspace:
    """Roof field with optional free bands for overhangs at configured heights."""

    @classmethod
    def for_fleet(cls, grid, surface, minimum, nav):
        return cls(grid, surface, minimum, float(nav.get("climb_clearance", 5.)),
                   body_radius=float(nav.get("body_radius", 0.)),
                   half_height=float(nav.get("body_half_height", 0.)))

    def __init__(self, grid, surface=None, minimum=5., clearance=5., ceiling=350.,
                 *, body_radius=0., half_height=0.):
        if not all(isfinite(x) and x >= 0 for x in (body_radius, half_height, clearance)):
            raise ValueError("aircraft dimensions and clearance must be finite and nonnegative")
        self.body_radius = body_radius
        self.half_height = half_height
        clearance = max(clearance, half_height)
        self.grid = grid
        self.minimum = float(minimum)
        self.ceiling = float(ceiling)
        self.cell = float(grid.cell_size)
        self.x0, self.y0 = grid.min_x, grid.min_y
        self.x1, self.y1 = grid.max_x, grid.max_y
        self.width, self.height = grid.width, grid.height
        detailed = getattr(grid, "surface_heights", None)
        roofs = (detailed + clearance if detailed is not None else
                 np.where(grid.obstacle_grid, grid.obstacle_height + clearance, minimum))
        self.floors = np.maximum(minimum, roofs)
        # Terrain and obstacle grids have different origins. Include every
        # overlapping terrain cell, not just the sample at the column centre.
        if detailed is None and surface is not None and surface.valid:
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
        self.floors = _expand(self.floors, self.cell, body_radius)
        self.peak = float(self.floors.max())
        self.rows = self.floors.tolist()
        # Conservative per-cell envelopes for one tick and the cruise preview.
        # Max-pool each axis separately to avoid constructing a dense 4D window.
        self._local_peaks = {}
        for radius in (1, 3):
            peak = self.floors
            for axis in (0, 1):
                pad = [(0, 0), (0, 0)]
                pad[axis] = (radius, radius)
                line = np.pad(peak, pad, mode="edge")
                peak = np.lib.stride_tricks.sliding_window_view(line, 2*radius+1, axis).max(-1)
            self._local_peaks[radius] = peak
        self.layers = {}
        self.passages = {}
        self.bands = {}
        for level, (bottom, top) in getattr(grid, "passage_layers", {}).items():
            if not self.minimum <= level <= self.ceiling:
                continue
            low = np.maximum(_expand(bottom, self.cell, body_radius)+clearance, self.minimum)
            high = np.minimum(_expand(top, self.cell, body_radius, underside=True)-clearance, self.ceiling)
            candidates = (low <= level) & (level <= high) & (self.floors > level)
            # Do not open enclosed voids inside buildings. Enter from ordinary
            # airspace at this height through a face, never just a corner.
            open_air = self.floors <= level
            while True:
                adjacent = np.zeros_like(open_air)
                adjacent[1:] |= open_air[:-1]
                adjacent[:-1] |= open_air[1:]
                adjacent[:, 1:] |= open_air[:, :-1]
                adjacent[:, :-1] |= open_air[:, 1:]
                add = candidates & adjacent & ~open_air
                if not add.any():
                    break
                open_air |= add
            keys = np.argwhere(candidates & open_air)
            if len(keys):
                self.passages[level] = open_air
                for i, j in keys:
                    self.bands.setdefault((i, j), []).append((low[i, j], high[i, j]))

    def _in_passage(self, i, j, lo, hi):
        return any(a <= lo+1e-7 and hi <= b+1e-7 for a, b in self.bands.get((i, j), ()))

    def project(self, point):
        """Clamp to the map, then lift only points below their local clearance."""
        x, y, z = float(point[0]), float(point[1]), float(point[2])
        if not self.x0 <= x <= self.x1:
            x = min(self.x1, max(self.x0, x))
        if not self.y0 <= y <= self.y1:
            y = min(self.y1, max(self.y0, y))
        if z > self.ceiling:
            z = self.ceiling
        if z >= self.peak:
            return x, y, z
        # Bounds are inclusive. The same in-range indexing is used by clear().
        i, j = int((x-self.x0)/self.cell), int((y-self.y0)/self.cell)
        height = self.rows[i][j]
        if z >= height or (self.bands and self._in_passage(i, j, z, z)):
            return x, y, z
        return x, y, height

    def spans(self, a, b):
        """Entry/exit fractions and the top floor of each crossed cell."""
        for lo, hi, i, j in self._cells(a, b):
            yield lo, hi, self.rows[i][j]

    def _cells(self, a, b):
        """DDA supercover. Yield entry/exit fractions and indices including corner touches."""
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
            if stop >= 1. - 1e-12:
                # An accumulated grid step can land one ULP before the goal.
                # Keep a final vertical descent in the actual destination cell.
                yield t, 1., i, j
                return
            yield t, stop, i, j
            if abs(tx - ty) < 1e-12:
                yield stop, stop, i+sx, j
                yield stop, stop, i, j+sy
                i, j = i+sx, j+sy
                tx, ty = tx+ux, ty+uy
            elif tx < ty:
                i, tx = i+sx, tx+ux
            else:
                j, ty = j+sy, ty+uy
            t = stop

    def open_steps(self, positions, velocities, dt, *, preview=False):
        """Certify unobstructed short legs in bulk for already projected starts.

        The query is conservative. A False entry still needs the exact sweep,
        including passages below roofs, corner contacts and longer movements.
        """
        radius = 3 if preview else 1
        x, y, z = positions.T
        dx, dy, dz = velocities.T * dt
        xx, yy, zz = x + dx, y + dy, z + dz
        i = ((x-self.x0)/self.cell).astype(np.intp)
        j = ((y-self.y0)/self.cell).astype(np.intp)
        high = self._local_peaks[radius][i, j]
        # Test the actual destination cells. A displacement just below one
        # cell can still reach the second neighbour after floating-point rounding.
        u = np.floor((xx-self.x0)/self.cell)
        v = np.floor((yy-self.y0)/self.cell)
        return ((np.abs(u-i) <= radius) & (np.abs(v-j) <= radius)
                & (xx >= self.x0) & (xx <= self.x1) & (yy >= self.y0) & (yy <= self.y1)
                & (np.minimum(z, zz) >= high) & (np.maximum(z, zz) <= self.ceiling))

    def clear_batch(self, points, deadline=inf):
        """Accept an unobstructed bounding box at once, otherwise sweep the legs."""
        x, y, z = points.min(axis=(0, 1))
        u, v, w = points.max(axis=(0, 1))
        if x < self.x0 or u > self.x1 or y < self.y0 or v > self.y1 or w > self.ceiling:
            return False
        i, j = self.grid.world_to_grid(x, y)
        k, l = self.grid.world_to_grid(u, v)
        if z >= self.floors[i:k+1, j:l+1].max():
            return True
        paths = points.tolist()
        return all(perf_counter() < deadline and self.clear(a, b) for left, right in zip(paths, paths[1:])
                   for a, b in zip(left, right))

    def clear(self, a, b):
        if not (self.x0 <= a[0] <= self.x1 and self.y0 <= a[1] <= self.y1
                and self.minimum-1e-7 <= a[2] <= self.ceiling):
            return False
        if not (self.x0 <= b[0] <= self.x1 and self.y0 <= b[1] <= self.y1
                and self.minimum-1e-7 <= b[2] <= self.ceiling):
            return False
        # Most per-frame sweeps remain inside one cell. The bounds above
        # guarantee nonnegative grid coordinates for both endpoints.
        low = a[2] if a[2] < b[2] else b[2]
        if low >= self.peak:
            return True
        i, j = int((b[0]-self.x0)/self.cell), int((b[1]-self.y0)/self.cell)
        if (i == int((a[0]-self.x0)/self.cell) and j == int((a[1]-self.y0)/self.cell)
                and low+1e-7 >= self.rows[i][j]):
            return True
        if b[2]+1e-7 < self.rows[i][j] and not self._in_passage(i, j, b[2], b[2]):
            return False
        dz = b[2]-a[2]
        for lo, hi, i, j in self._cells(a, b):
            bottom = a[2]+dz*(lo if dz >= 0 else hi)
            if bottom+1e-7 < self.rows[i][j]:
                if not self.bands or not self._in_passage(i, j, bottom, a[2]+dz*(hi if dz >= 0 else lo)):
                    return False
        return True

    def over(self, a, b):
        """Taut upper envelope in the vertical plane through a and b."""
        if max(a[2], b[2]) > self.ceiling:
            return []
        if min(a[2], b[2]) >= self.peak:
            return [a, b]
        if self.bands and any(p[2] < self.floors[self.grid.world_to_grid(*p[:2])] for p in (a, b)):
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

        for lo, hi, i, j in self._cells(a, b):
            z = self.rows[i][j]
            if z > self.ceiling:
                return []
            if z > a[2]+dz*(lo if dz >= 0 else hi)+1e-7:
                # Small vertical allowance for continuous tracking near a crest.
                top = min(z+0.6, self.ceiling)
                # The footprint often spans a whole row of identical roofs.
                # Extending a horizontal hull edge needs no further slope tests.
                if len(hull) > 1 and hull[-1][1] == hull[-2][1] == top:
                    hull[-1] = (hi, top)
                else:
                    push(lo, top)
                    push(hi, top)
        push(1., b[2])
        path = [a]
        for t, z in hull[1:-1]:
            point = ((*b[:2], z) if t == 1. else
                     (a[0]+t*(b[0]-a[0]), a[1]+t*(b[1]-a[1]), z))
            if point != path[-1] and point != b:
                path.append(point)
        path.append(b)
        return path

    def _bypasses(self, a, b, profile, deadline):
        """Try a short lateral offset near the highest obstruction.

        Each leg gets a new vertical profile, so crossing lower roofs is allowed.
        A single bend costs linear time even on fine grids and long routes.
        """
        span = dist(a[:2], b[:2])
        if span < self.cell:
            return
        crest = max(profile[1:-1], key=lambda p: p[2])
        t = min(.85, max(.15, dist(a[:2], crest[:2])/span))
        x, y, z = (u+t*(v-u) for u, v in zip(a, b))
        offset = max(self.cell*1.5, min(48., span*.09, (crest[2]-z)*.7))
        dx, dy = offset*(b[1]-a[1])/span, offset*(a[0]-b[0])/span
        for side in (1., -1.):
            if perf_counter() >= deadline:
                return
            mid = self.project((x+side*dx, y+side*dy, z))
            if mid[2] >= crest[2]:
                continue
            first = self.over(a, mid)
            if first and perf_counter() < deadline:
                second = self.over(mid, b)
                if second:
                    yield self._tauten(first + second[1:])

    def route(self, start, goal, deadline):
        """Use the direct distance as a lower bound for spending time on alternatives."""
        a, b = self.project(start), self.project(goal)
        if max(a[2], b[2]) > self.ceiling:
            return []
        if self.passages and self.clear(a, b):
            return [a, b]
        under = self.passages and any(p[2] < self.floors[self.grid.world_to_grid(*p[:2])]
                                      for p in (a, b))
        best = [] if under else self.over(a, b)
        direct = dist(a, b)
        cost = length(best) if best else inf
        for level in self.passages:
            if cost <= direct*1.015 or perf_counter() >= deadline:
                break
            enter, leave = (*a[:2], level), (*b[:2], level)
            if not (self.clear(a, enter) and self.clear(leave, b)):
                continue
            if self.clear(enter, leave):
                candidate = [a, enter, leave, b]
            else:
                candidate = self._detour(a, b, level, deadline)
            trial = length(candidate) if candidate else inf
            if trial < cost:
                best, cost = candidate, trial
        if under:
            return best
        if len(best) == 2 or cost <= direct*1.015:
            return best
        if best and cost > direct*1.04 and perf_counter() < deadline:
            for path in self._bypasses(a, b, best, deadline):
                trial = length(path)
                if trial < cost:
                    best, cost = path, trial
                    if cost <= direct*1.015:
                        return best
        # Intermediate layers allow flight above low roofs and around high
        # ones. Only use them to find XY corridors, then solve Z independently.
        low = max(self.minimum, min(a[2], b[2]) // 5 * 5)
        peak = max((q[2] for q in best), default=self.ceiling)
        middle = min(self.ceiling, ceil(max(a[2], b[2], peak*.45)/5)*5)
        levels = [middle, low]
        if cost > direct*1.08:
            levels.insert(1, min(self.ceiling, ceil(peak*.75/5)*5))
        for level in dict.fromkeys(levels):
            if perf_counter() >= deadline:
                break
            candidate = self._detour(a, b, level, deadline)
            trial = length(candidate) if candidate else inf
            if trial < cost:
                best, cost = candidate, trial
                if cost <= direct*1.015:
                    break
        return best

    @staticmethod
    def _tauten(points):
        """Remove intermediate descents along a fixed XY track before testing shortcuts."""
        if len(points) < 4:
            return points
        along = [0.]
        hull = [0]
        for i in range(1, len(points)):
            p, q = points[i-1], points[i]
            along.append(along[-1]+dist(p[:2], q[:2]))
            while len(hull) > 1:
                j, k = hull[-2], hull[-1]
                left = (points[k][2]-points[j][2])*(along[i]-along[k])
                right = (q[2]-points[k][2])*(along[k]-along[j])
                if left > right+1e-9:
                    break
                hull.pop()
            hull.append(i)
        path = [points[0]]
        for i, j in zip(hull, hull[1:]):
            dz = points[j][2]-points[i][2]
            for k in range(i+1, j):
                z = points[i][2]+dz*(along[k]-along[i])/max(along[j]-along[i], 1e-9)
                path.append((*points[k][:2], max(z, points[k][2])))
            path.append(points[j])
        return path

    def _detour(self, a, b, level, deadline):
        if level not in self.layers:
            blocked = ~self.passages[level] if level in self.passages else self.floors > level
            padded = np.ones((self.width+2, self.height+2), dtype=bool)
            padded[1:-1, 1:-1] = blocked
            self.layers[level] = SimpleNamespace(width=self.width, height=self.height,
                                                 _bordered=padded.tobytes())
        start_cell, end_cell = self.grid.world_to_grid(*a[:2]), self.grid.world_to_grid(*b[:2])
        layer = self.layers[level]
        remaining = deadline - perf_counter()
        if remaining <= 0:
            return []
        # The search supplies a corridor. Compare candidates by their actual
        # 3D length, never by the weighted priority used to find them.
        cells = _a_star_cells(start_cell, end_cell, layer, remaining, metric=True, weight=1.5)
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
            if not self.clear(via[i], via[j]):
                # Binary search need only find a visible vertex. Visibility can be
                # nonmonotonic, so verify each segment before appending it.
                lo, hi = i, j
                while hi-lo > 1:
                    mid = (lo+hi)//2
                    if self.clear(via[i], via[mid]):
                        lo = mid
                    else:
                        hi = mid
                j = lo
            if j == i or perf_counter() >= deadline:
                return []
            result.append(via[j])
            i = j
        if level in self.passages:
            if not self.clear(a, via[0]) or not self.clear(via[-1], b):
                return []
            return [a, *result, b]
        # A level search only determines XY. Lift the whole track over the roofs.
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
            path.extend(leg[1:])
        smooth = [a]
        for wp in self._tauten(path)[1:]:
            while len(smooth) >= 2 and self.clear(smooth[-2], wp):
                smooth.pop()
            smooth.append(wp)
        return smooth
