"""Find people walking towards the truck's path from the raw LiDAR obstacle points.

The stock clustering and CenterPoint lose a person beyond about 25 m, where only 3-8 points hit them.
A few points are enough to see that a small thing keeps moving, so this looks at movement over time.
Input is LiDAR only; a thing that does not move is never reported before it has been seen walking.
"""
from collections import deque
import math

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

SIDE_M = 9.0            # look this far to both sides of the planned path
AHEAD_M = 65.0
LINK_M = 0.55           # points closer than this belong together
SIZE_M = 1.3            # larger things are not people
TOP_M = 2.2             # above base_link; higher things are poles, trees, vehicles
WINDOW_S = 1.6          # movement is judged over this time
SPAN_S = 0.55
HITS = 4
MOVED_M = 0.6
SPEED = (0.45, 6.0)
ACROSS = 0.4            # speed across the path; walls and fences only seem to slide along it
KEEP_S = 1.2            # keep a known person this long without points


def cross2(ax, ay, bx, by):
    return ax * by - ay * bx


def along_path(path, xy):
    """(distance along path, signed offset: + left) of every point; nearest path segment."""
    a, b = path[:-1], path[1:]
    d = b - a; n = np.hypot(d[:, 0], d[:, 1]); ok = n > 1e-3; a, d, n = a[ok], d[ok], n[ok]
    if len(a) == 0: return None
    s0 = np.concatenate([[0.0], np.cumsum(n)[:-1]])
    i = cKDTree(a + d / 2).query(xy)[1]
    r = xy - a[i]; u = d[i] / n[i][:, None]
    return s0[i] + (r * u).sum(1), cross2(u[:, 0], u[:, 1], r[:, 0], r[:, 1])


def clusters(points):
    """Small separate groups -> [(x, y, count)]."""
    if len(points) == 0: return []
    _, first, counts = np.unique(np.floor(points / 0.15).astype(np.int64), axis=0, return_index=True, return_counts=True)
    points = points[first]
    tree = cKDTree(points[:, :2]); pairs = tree.query_pairs(LINK_M, output_type='ndarray')
    m = len(points)
    k, lab = connected_components(coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(m, m)), directed=False)
    out = []
    order = np.argsort(lab); cuts = np.flatnonzero(np.diff(lab[order])) + 1
    for idx in np.split(order, cuts):
        q = points[idx]; lo, hi = q.min(0), q.max(0)
        if math.hypot(hi[0] - lo[0], hi[1] - lo[1]) > SIZE_M or hi[2] > TOP_M: continue
        out.append(((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, int(counts[idx].sum())))
    return out


class Walker:
    count = 0

    def __init__(self, t, x, y):
        Walker.count += 1
        self.id = Walker.count; self.seen = deque([(t, x, y)]); self.person = False; self.side = None; self.vx = self.vy = 0.0

    @property
    def last(self): return self.seen[-1][0]

    def at(self, t):
        s = self.seen[-1]; dt = min(max(t - s[0], 0.0), KEEP_S)
        return s[1] + self.vx * dt, s[2] + self.vy * dt

    def add(self, t, x, y, side=None):
        """side: unit vector across the path here, pointing to the path."""
        self.seen.append((t, x, y)); self.side = side
        while t - self.seen[0][0] > WINDOW_S: self.seen.popleft()
        h = np.array(self.seen); span = h[-1, 0] - h[0, 0]
        if len(h) < 3 or span < 0.25: return
        u = h[:, 0] - h[:, 0].mean(); g = (u * u).sum()
        self.vx, self.vy = float((u * h[:, 1]).sum() / g), float((u * h[:, 2]).sum() / g)
        if self.person or len(h) < HITS or span < SPAN_S: return
        v = math.hypot(self.vx, self.vy)
        if not SPEED[0] <= v <= SPEED[1] or v * span < MOVED_M: return
        if self.side is not None:
            across = self.vx * self.side[0] + self.vy * self.side[1]
            if across < ACROSS or across < 0.6 * v: return      # not coming towards the path
        rx = h[:, 1] - h[:, 1].mean() - self.vx * u; ry = h[:, 2] - h[:, 2].mean() - self.vy * u
        if math.sqrt(float((rx * rx + ry * ry).mean())) > 0.12 + 0.1 * v * span: return
        steps = np.diff(h[:, 1]) * self.vx + np.diff(h[:, 2]) * self.vy     # really keeps going the same way
        if (steps > 0).mean() < 0.7: return
        self.person = True


class PeopleFinder:
    def __init__(self):
        self.tracks = []

    def step(self, now, points, ego, path, vehicles=()):
        """points: N x 3 (map x, map y, height above base_link); ego: (x, y, yaw); path: M x 2 in map;
        vehicles: [(x, y, yaw, length, width)] already known. Returns the walkers seen (Walker objects)."""
        if self.tracks and now < max(t.last for t in self.tracks) - 1.0: self.tracks = []
        found = []
        if len(points) and path is not None and len(path) > 1:
            box = (np.abs(points[:, 0] - ego[0]) < AHEAD_M + 10) & (np.abs(points[:, 1] - ego[1]) < AHEAD_M + 10)
            points = points[box]
            q = along_path(path, points[:, :2]) if len(points) else None
            e = along_path(path, np.array([[ego[0], ego[1]]]))
            if q is not None:
                s = q[0] - e[0][0]
                near = points[(s > 3.0) & (s < AHEAD_M) & (np.abs(q[1]) < SIDE_M)]
                found = clusters(near)
        mid = path[:-1] + np.diff(path, axis=0) / 2 if path is not None and len(path) > 1 else None
        for x, y, yaw, l, w in vehicles:       # corners of a vehicle seem to move while we pass it
            c, s_ = math.cos(yaw), math.sin(yaw)
            found = [f for f in found if not (abs((f[0] - x) * c + (f[1] - y) * s_) < l / 2 + 1.0 and
                                              abs(-(f[0] - x) * s_ + (f[1] - y) * c) < w / 2 + 1.0)]
        free = set(range(len(found))); cand = []
        for t in self.tracks:
            px, py = t.at(now); gate = 0.6 if not t.person else 0.9
            gate += 2.0 * min(now - t.last, 0.5) if len(t.seen) < 3 else 0.0
            for i in free:
                d = math.hypot(found[i][0] - px, found[i][1] - py)
                if d < gate: cand.append((d, t, i))
        taken = set()
        for d, t, i in sorted(cand, key=lambda c: c[0]):
            if i in free and id(t) not in taken:
                j = int(np.argmin(np.hypot(mid[:, 0] - found[i][0], mid[:, 1] - found[i][1])))
                u = path[j + 1] - path[j]; u = u / max(float(np.hypot(*u)), 1e-6)
                off = cross2(u[0], u[1], found[i][0] - mid[j][0], found[i][1] - mid[j][1])
                t.add(now, found[i][0], found[i][1], (u[1], -u[0]) if off > 0 else (-u[1], u[0])); free.discard(i); taken.add(id(t))
        self.tracks = [t for t in self.tracks if now - t.last < (KEEP_S if t.person else 0.5)]
        self.tracks += [Walker(now, found[i][0], found[i][1]) for i in free]
        return [t for t in self.tracks if t.person]
