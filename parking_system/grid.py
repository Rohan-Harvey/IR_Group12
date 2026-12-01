import math

import numpy as np

from .geometry import to_world

OCCUPIED, FREE = 65, 25


class LogOddsGrid:
    L_FREE, L_HIT, L_MIN, L_MAX, L_OCCUPIED = -0.4, 0.85, -2.0, 3.5, 1.2

    def __init__(self, centre, size=160.0, resolution=0.1):
        self.resolution = resolution
        self.cells = int(size/resolution)
        self.origin = np.asarray(centre[:2], dtype=float) - size/2
        self.logodds = np.zeros((self.cells, self.cells), dtype=np.float32)

    def index(self, points):
        ij = np.floor((np.asarray(points) - self.origin)/self.resolution).astype(int)
        inside = np.all((ij >= 0) & (ij < self.cells), axis=-1)
        return ij[..., 0], ij[..., 1], inside

    def update(self, sensor_pose, angles, ranges, max_range):
        ranges = np.asarray(ranges, dtype=float)
        valid = np.isfinite(ranges) | np.isposinf(ranges)
        ranges = np.where(np.isfinite(ranges), ranges, max_range)[valid]
        angles = np.asarray(angles)[valid] + sensor_pose[2]
        hit = ranges < max_range - 0.05
        reach = np.minimum(ranges, max_range)
        steps = np.arange(0.0, max_range, self.resolution*0.7)
        along = steps[None, :] < (reach[:, None] - self.resolution)
        xs = sensor_pose[0] + np.cos(angles)[:, None]*steps[None, :]
        ys = sensor_pose[1] + np.sin(angles)[:, None]*steps[None, :]
        free = np.stack((xs[along], ys[along]), axis=-1)
        ends = np.column_stack((sensor_pose[0] + np.cos(angles[hit])*ranges[hit],
                                sensor_pose[1] + np.sin(angles[hit])*ranges[hit]))
        for points, value in ((free, self.L_FREE), (ends, self.L_HIT)):
            i, j, inside = self.index(points)
            cells = np.unique(np.column_stack((i[inside], j[inside])), axis=0)
            if len(cells):
                self.logodds[cells[:, 1], cells[:, 0]] += value
        np.clip(self.logodds, self.L_MIN, self.L_MAX, out=self.logodds)

    def lookup(self, points):
        i, j, inside = self.index(points)
        out = np.zeros(inside.shape, dtype=np.float32)
        out[inside] = self.logodds[j[inside], i[inside]]
        return out


class ObstacleMap:
    def __init__(self, data, width, height, resolution, origin, low=None):
        self.data = np.asarray(data, dtype=np.int16).reshape(height, width)
        self.resolution = resolution
        self.origin = np.asarray(origin, dtype=float)
        self.low = low

    def classify(self, points, ground_free=False):
        points = np.asarray(points, dtype=float).reshape(-1, 2)
        c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
        d = points - self.origin[:2]
        i = np.floor((c*d[:, 0] + s*d[:, 1])/self.resolution).astype(int)
        j = np.floor((-s*d[:, 0] + c*d[:, 1])/self.resolution).astype(int)
        inside = (i >= 0) & (i < self.data.shape[1]) & (j >= 0) & (j < self.data.shape[0])
        value = np.full(len(points), -1, dtype=np.int16)
        value[inside] = self.data[j[inside], i[inside]]
        occupied = value >= OCCUPIED
        free = (value >= 0) & (value <= FREE)
        if self.low is not None:
            low = self.low.lookup(points)
            occupied |= low > self.low.L_OCCUPIED
            if ground_free:
                free &= low < 0
        return occupied, free & ~occupied

    def rectangle(self, frame, x0, x1, y0, y1, step=0.05):
        xs = np.arange(x0, x1 + 1e-9, step)
        ys = np.arange(y0, y1 + 1e-9, step)
        grid = np.stack(np.meshgrid(xs, ys), axis=-1).reshape(-1, 2)
        return to_world(frame, grid)

    def summary(self, points):
        occupied, free = self.classify(points)
        return int(occupied.sum()), float(free.mean()) if len(points) else 0.0

    def ray(self, start, direction, length, step=0.05):
        s = np.arange(0.0, length, step)
        points = np.asarray(start)[None, :2] + s[:, None]*np.array([math.cos(direction),
                                                                    math.sin(direction)])
        occupied, _ = self.classify(points)
        hits = np.flatnonzero(occupied)
        return float(s[hits[0]]) if len(hits) else None
