"""Deterministic grid ray casting and collision-checked planar rover motion.

This is a kinematic Nav2 rehearsal, not a contact/traction or localization model.
Unknown map cells are opaque and impassable; no unseen geometry is invented.
"""

import math
import numpy as np


class GridWorld:
    def __init__(self, data, resolution, origin=(0.0, 0.0, 0.0), occupied=65):
        self.data = np.array(data, dtype=np.int16)
        self.resolution = float(resolution)
        self.origin = tuple(origin)
        self.occupied = occupied
        if (
            self.data.ndim != 2
            or not self.data.size
            or not math.isfinite(self.resolution)
            or self.resolution <= 0
        ):
            raise ValueError("Invalid occupancy grid")
        if not np.isfinite(origin).all() or np.any(
            (self.data < -1) | (self.data > 100)
        ):
            raise ValueError("Invalid grid origin/occupancy values")
        self.height, self.width = self.data.shape

    def to_grid(self, points):
        x, y, yaw = self.origin
        c, s = math.cos(yaw), math.sin(yaw)
        return (
            (np.asarray(points) - [x, y])
            @ np.array([[c, -s], [s, c]])
            / self.resolution
        )

    def blocked(self, x, y):
        return (
            x < 0
            or y < 0
            or x >= self.width
            or y >= self.height
            or self.data[y, x] < 0
            or self.data[y, x] >= self.occupied
        )

    def ray(self, x, y, angle, max_range):
        gx, gy = self.to_grid([[x, y]])[0]
        direction = angle - self.origin[2]
        dx, dy = (
            math.cos(direction) / self.resolution,
            math.sin(direction) / self.resolution,
        )
        ix, iy = math.floor(gx), math.floor(gy)
        if self.blocked(ix, iy):
            return 0.0
        sx, sy = (1 if dx >= 0 else -1), (1 if dy >= 0 else -1)
        tx = ((ix + 1 if sx > 0 else ix) - gx) / dx if abs(dx) > 1e-12 else math.inf
        ty = ((iy + 1 if sy > 0 else iy) - gy) / dy if abs(dy) > 1e-12 else math.inf
        dtx, dty = (
            (abs(1 / dx) if abs(dx) > 1e-12 else math.inf),
            (abs(1 / dy) if abs(dy) > 1e-12 else math.inf),
        )
        while True:
            distance = min(tx, ty)
            if distance >= max_range:
                return math.inf
            if abs(tx - ty) < 1e-10:
                if self.blocked(ix + sx, iy) or self.blocked(ix, iy + sy):
                    return max(0.0, distance)
                ix += sx
                iy += sy
                tx += dtx
                ty += dty
            elif tx < ty:
                ix += sx
                tx += dtx
            else:
                iy += sy
                ty += dty
            if self.blocked(ix, iy):
                return max(0.0, distance)

    def footprint_free(self, pose, footprint):
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        polygon = self.to_grid(
            np.asarray(footprint) @ np.array([[c, s], [-s, c]]) + [x, y]
        )
        low = polygon.min(axis=0)
        high = polygon.max(axis=0)
        if np.any(low < 0) or high[0] >= self.width or high[1] >= self.height:
            return False
        # Convex polygon/cell separating-axis test checks area, not just corners.
        edges = np.roll(polygon, -1, axis=0) - polygon
        axes = np.concatenate(
            (np.eye(2), np.stack((-edges[:, 1], edges[:, 0]), axis=1))
        )
        projections = polygon @ axes.T
        pmin = projections.min(axis=0)
        pmax = projections.max(axis=0)
        for iy in range(math.floor(low[1]), math.floor(high[1]) + 1):
            for ix in range(math.floor(low[0]), math.floor(high[0]) + 1):
                if not self.blocked(ix, iy):
                    continue
                cell = (
                    np.array([[ix, iy], [ix + 1, iy], [ix + 1, iy + 1], [ix, iy + 1]])
                    @ axes.T
                )
                if not np.any(
                    (cell.max(axis=0) < pmin - 1e-10)
                    | (cell.min(axis=0) > pmax + 1e-10)
                ):
                    return False
        return True


def integrate(pose, v, w, dt):
    x, y, yaw = pose
    end = yaw + w * dt
    if abs(w) < 1e-9:
        x += v * dt * math.cos(yaw)
        y += v * dt * math.sin(yaw)
    else:
        x += v / w * (math.sin(end) - math.sin(yaw))
        y += v / w * (math.cos(yaw) - math.cos(end))
    return x, y, math.atan2(math.sin(end), math.cos(end))


def move_checked(world, pose, footprint, v, w, dt):
    if not all(math.isfinite(a) for a in (*pose, v, w, dt)) or dt < 0:
        raise ValueError("Invalid motion")
    if not world.footprint_free(pose, footprint):
        return tuple(pose), False
    radius = float(np.linalg.norm(footprint, axis=1).max())
    steps = max(
        1, math.ceil((abs(v) + abs(w) * radius) * dt / (world.resolution * 0.2))
    )
    current = tuple(pose)
    for _ in range(steps):
        candidate = integrate(current, v, w, dt / steps)
        if not world.footprint_free(candidate, footprint):
            return current, False
        current = candidate
    return current, True


def estimate_floor(points):
    """Flat-floor suggestion from a stationary gravity-aligned scan, below table."""
    p = np.asarray(points)
    p = p[np.isfinite(p).all(axis=1)]
    r = np.linalg.norm(p[:, :2], axis=1)
    p = p[(p[:, 2] < -0.2) & (p[:, 2] > -2.5) & (r > 0.7) & (r < 12.0)]
    if len(p) < 200:
        return None
    bins = np.arange(-2.5, -0.19, 0.02)
    counts, edges = np.histogram(p[:, 2], bins)
    best = None
    for index in np.argsort(counts)[-12:]:
        z = (edges[index] + edges[index + 1]) / 2
        band = p[np.abs(p[:, 2] - z) < 0.035]
        if len(band) < 100:
            continue
        span = np.ptp(band[:, :2], axis=0)
        cells = len(np.unique(np.floor(band[:, :2] / 0.2).astype(np.int64), axis=0))
        if min(span) < 1.5 or cells < 30:
            continue
        score = cells
        if best is None or score > best[0]:
            best = (score, float(np.median(band[:, 2])))
    return None if best is None else best[1]


class StationaryGrid:
    """Preview projection of actually observed points; no height guess when floor unseen."""

    def __init__(self, resolution=0.1, size=250):
        self.resolution = resolution
        self.size = size
        self.origin = -size * resolution / 2
        self.logs = np.zeros((size, size), dtype=np.float32)
        self.seen = np.zeros((size, size), dtype=bool)
        self.ground = None

    def reset(self, ground):
        self.logs.fill(0)
        self.seen.fill(False)
        self.ground = ground

    def cell(self, xy):
        return np.floor((np.asarray(xy) - self.origin) / self.resolution).astype(int)

    @staticmethod
    def line(start, end):
        x, y = map(int, start)
        ex, ey = map(int, end)
        dx = abs(ex - x)
        dy = -abs(ey - y)
        sx = 1 if x < ex else -1
        sy = 1 if y < ey else -1
        error = dx + dy
        while True:
            yield x, y
            if x == ex and y == ey:
                break
            twice = 2 * error
            if twice >= dy:
                error += dy
                x += sx
            if twice <= dx:
                error += dx
                y += sy

    def update(self, points, sensor_xy):
        p = np.asarray(points)
        p = p[np.isfinite(p).all(axis=1)]
        radius = np.linalg.norm(p[:, :2] - sensor_xy, axis=1)
        if self.ground is None:
            use = (p[:, 2] >= -0.15) & (p[:, 2] <= 0.35)
            obstacle = use.copy()
        else:
            use = (p[:, 2] >= self.ground - 0.06) & (p[:, 2] <= self.ground + 1.9)
            obstacle = use & (p[:, 2] >= self.ground + 0.08)
        use &= (radius >= 0.5) & (radius <= 12.0)
        occupied = set()
        for x, y in self.cell(p[obstacle & use, :2]):
            if 0 <= x < self.size and 0 <= y < self.size:
                occupied.add((int(x), int(y)))
        selected = p[use]
        r = radius[use]
        if not len(selected):
            return
        angles = (
            (
                np.arctan2(selected[:, 1] - sensor_xy[1], selected[:, 0] - sensor_xy[0])
                + math.pi
            )
            * 720
            / (2 * math.pi)
        )
        bins = np.minimum(719, angles.astype(int))
        order = np.argsort(-r)
        _, indices = np.unique(bins[order], return_index=True)
        start = self.cell(sensor_xy)
        free = set()
        for endpoint in self.cell(selected[order[indices], :2]):
            for x, y in self.line(start, endpoint):
                if 0 <= x < self.size and 0 <= y < self.size:
                    free.add((x, y))
        for x, y in free - occupied:
            # The scanner's blind/under-table region has not been observed at ground level.
            cx = (x + 0.5) * self.resolution + self.origin - sensor_xy[0]
            cy = (y + 0.5) * self.resolution + self.origin - sensor_xy[1]
            if cx * cx + cy * cy < 0.25:
                continue
            self.logs[y, x] = max(-4.0, self.logs[y, x] - 0.3)
            self.seen[y, x] = True
        for x, y in occupied:
            self.logs[y, x] = min(4.0, self.logs[y, x] + 0.9)
            self.seen[y, x] = True

    def occupancy(self):
        out = np.full(self.logs.shape, -1, dtype=np.int8)
        out[self.seen & (self.logs <= -0.25)] = 0
        out[self.seen & (self.logs >= 0.6)] = 100
        return out
