"""The map, and the free space of the formation centroid.

The formation only translates, so drone i sits at c + offset_i. It hits the
obstacle iff c is within R of (obstacle - offset_i). The centroid's forbidden
region is therefore the union of N discs, which is exact and much tighter than
one disc of radius R + max|offset|.
"""
import numpy as np

import config as cfg


class Space:
    def __init__(self, off, buffer=0.0, start=cfg.START, goal=cfg.GOAL):
        self.offsets = np.asarray(off, float)
        self.radius = cfg.OBSTACLE_RADIUS + cfg.DRONE_RADIUS + cfg.SAFETY_MARGIN + buffer
        self.centers = np.array(cfg.OBSTACLE_CENTER) - self.offsets
        self.lo = cfg.DRONE_RADIUS - self.offsets.min(axis=0)
        self.hi = cfg.MAP_SIZE - cfg.DRONE_RADIUS - self.offsets.max(axis=0)
        self.start, self.goal = np.array(start, float), np.array(goal, float)
        for name, p in (("start", self.start), ("goal", self.goal)):
            if not self.free(p):
                raise ValueError(f"{name} {p} is not free for this formation")

    def in_bounds(self, p):
        return np.all((p >= self.lo - 1e-9) & (p <= self.hi + 1e-9), axis=-1)

    def segments_free(self, a, b):
        """Exact test for segments a[k] -> b[k]: inside the map and outside every disc."""
        a, b = np.broadcast_arrays(np.atleast_2d(a), np.atleast_2d(b))
        ab = b - a
        ac = self.centers[None] - a[:, None]                       # (k, n, 2)
        denom = np.maximum((ab * ab).sum(1), 1e-12)[:, None]
        t = np.clip((ac * ab[:, None]).sum(2) / denom, 0.0, 1.0)
        gap = ac - t[..., None] * ab[:, None]
        clear = ((gap * gap).sum(2) >= self.radius ** 2 - 1e-9).all(1)
        return clear & self.in_bounds(a) & self.in_bounds(b)

    def free(self, p):
        return bool(self.segments_free(p, p)[0])

    def clearance(self, pts):
        """Smallest gap between any drone body and the true obstacle along pts."""
        drones = np.asarray(pts)[:, None] + self.offsets[None]
        d = np.linalg.norm(drones - np.array(cfg.OBSTACLE_CENTER), axis=2)
        return float(d.min() - cfg.OBSTACLE_RADIUS - cfg.DRONE_RADIUS)


def path_length(p):
    return float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum())


def reference_path(space, samples=4000):
    """Shortest path by geometry, independent of the planners.

    A taut string from start to goal passing one side of the (connected) disc
    union is that side of the convex hull of {start, goal, discs}. The discs are
    sampled, so the length is low by a relative amount of order 1/samples^2.
    Returns the shorter admissible side.
    """
    from scipy.spatial import ConvexHull

    th = np.linspace(0, 2 * np.pi, samples, endpoint=False)
    ring = space.radius * np.c_[np.cos(th), np.sin(th)]
    pts = np.vstack([space.start, space.goal] + [c + ring for c in space.centers])
    hull = list(ConvexHull(pts).vertices)                  # counter-clockwise
    if 0 not in hull or 1 not in hull:
        raise ValueError("start or goal lies inside the obstacle hull")
    i, j = hull.index(0), hull.index(1)
    ccw = lambda a, b: hull[a:b + 1] if a <= b else hull[a:] + hull[:b + 1]
    sides = [pts[ccw(i, j)], pts[ccw(j, i)][::-1]]
    ok = [s for s in sides if space.in_bounds(s).all()]
    if not ok:
        raise ValueError("no side of the obstacle fits inside the map")
    return min(ok, key=path_length)
