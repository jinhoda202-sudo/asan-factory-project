"""Steady standing vehicles out of flickering LiDAR detections. LiDAR input only.

Seen from behind, CenterPoint reports the same bus as car, bus, truck or
trailer from frame to frame and drops it for moments. The avoidance planner
then loses its target and the truck just stops. Here a vehicle that was seen
repeatedly at one place keeps one identity, the median pose and size, and the
class seen most. During a drop-out it is kept only while LiDAR points
still stand at that place (or it is beside the truck, where they can be hidden).
The far end of a long vehicle is not visible, so its reported length and centre jump
by metres while the face towards the truck stays put: position, matching and
motion are all judged on that face.
People and unknown objects always pass through untouched.
No ROS imports here, so the logic can be tested on its own.
"""
from collections import Counter, deque
import math

VEHICLES = (1, 2, 3, 4)          # car, truck, bus, trailer
CONFIRM_HITS, CONFIRM_SPAN_S = 6, 1.0   # seen this often over this time without moving
HISTORY_S = 4.0
STANDING_MPS = 1.0               # faster than this is traffic: never smoothed
MERGE_M = {1: 2.5}; MERGE_LONG_M = 4.5
KEEP_WITH_POINTS_S = 20.0        # drop-out bridged while points remain
KEEP_HIDDEN_S = 6.0              # beside/behind the cab
KEEP_BLIND_S = 0.8               # otherwise
# The planner never avoids a vehicle whose position changed by more than 1 m
# since it first saw it. Far away LiDAR places a standing vehicle up to 2 m off and
# corrects that on approach, so a corrected vehicle is registered anew - but only
# when its recent positions agree, i.e. it really stands.
REREGISTER_M = 0.6
AGREE_M, AGREE_S = 0.3, 0.8


class Seen:
    """One detection: t, x, y, yaw, length, width, height, z, label, speed, score, source."""
    __slots__ = ("t", "x", "y", "yaw", "l", "w", "h", "z", "label", "v", "p", "source", "fx", "fy", "away")

    def __init__(self, t, x, y, yaw, l, w, h, z, label, v, p, source=None):
        self.t, self.x, self.y, self.yaw, self.l, self.w, self.h, self.z = t, x, y, yaw, l, w, h, z
        self.label, self.v, self.p, self.source = label, v, p, source
        self.fx, self.fy, self.away = x, y, None

    def face(self, ego):
        """Middle of the side of the box that looks at the truck; away = unit vector from it to the centre."""
        if ego is None: return self
        c, s = math.cos(self.yaw), math.sin(self.yaw); dx, dy = self.x - ego[0], self.y - ego[1]
        along, across = dx * c + dy * s, -dx * s + dy * c
        if abs(along) >= abs(across): ax, ay, half = math.copysign(1, along) * c, math.copysign(1, along) * s, self.l / 2
        else: ax, ay, half = -math.copysign(1, across) * s, math.copysign(1, across) * c, self.w / 2
        self.fx, self.fy, self.away = self.x - ax * half, self.y - ay * half, (ax, ay, abs(along) >= abs(across))
        return self


def median(values):
    values = sorted(values)
    return values[len(values) // 2]


def axis_mean(yaws):
    """Mean heading; opposite headings count as the same axis. Keeps the sense of the majority."""
    a = math.atan2(sum(math.sin(2 * y) for y in yaws), sum(math.cos(2 * y) for y in yaws)) / 2
    return a if sum(math.cos(y - a) for y in yaws) >= 0 else a + math.pi


class Track:
    def __init__(self, seen, ego=None):
        self.ref = ego               # the face seen first stays the reference, also while passing
        self.history = deque([seen]); self.votes = Counter({seen.label: seen.p})
        self.hits = 1; self.first = self.last = seen.t; self.confirmed = False; self.supported = seen.t
        self.source = seen.source; self.moving = 0
        self.since = seen.t; self.identity = 0; self.registered = None   # identity changes -> caller gives a new object id

    def add(self, seen):
        self.history.append(seen)
        while seen.t - self.history[0].t > HISTORY_S: self.history.popleft()
        self.votes[seen.label] += max(seen.p, 0.05)
        self.hits += 1; self.last = self.supported = seen.t; self.source = seen.source
        self.moving = self.moving + 1 if self.travelled() else 0
        if self.moving >= 3: self.confirmed = False; self.since = seen.t   # traffic: prove standing again
        if not self.confirmed and self.stands(): self.confirmed = True

    def stands(self):
        h = [s for s in self.history if s.t >= self.since]
        if len(h) < CONFIRM_HITS or h[-1].t - h[0].t < CONFIRM_SPAN_S: return False
        n = max(2, len(h) // 3); a, b = h[:n], h[-n:]; dt = median([s.t for s in b]) - median([s.t for s in a])
        return math.hypot(median([s.fx for s in b]) - median([s.fx for s in a]),
                          median([s.fy for s in b]) - median([s.fy for s in a])) < 0.6 * STANDING_MPS * dt

    def travelled(self):
        """Really under way: the face moved steadily during the last 1.5 s (not one jump, not the tracker's speed alone)."""
        bins = [[s for s in self.history if a <= self.last - s.t < a + 0.5] for a in (0.0, 0.5, 1.0)]
        if any(len(b) < 2 for b in bins):
            return len(self.history) >= 3 and all(s.v > 2 * STANDING_MPS for s in list(self.history)[-3:]) \
                and math.hypot(self.history[-1].fx - self.history[0].fx, self.history[-1].fy - self.history[0].fy) \
                > STANDING_MPS * max(0.3, self.history[-1].t - self.history[0].t)
        m = [(median([s.fx for s in b]), median([s.fy for s in b])) for b in bins]
        u, v = (m[0][0] - m[1][0], m[0][1] - m[1][1]), (m[1][0] - m[2][0], m[1][1] - m[2][1])
        step = 0.5 * STANDING_MPS
        return math.hypot(*u) > step and math.hypot(*v) > step and u[0] * v[0] + u[1] * v[1] > 0.7 * math.hypot(*u) * math.hypot(*v)

    def estimate(self):
        h = self.history; label = self.votes.most_common(1)[0][0]
        same = [s for s in h if s.label == label] or list(h)
        yaw = axis_mean([s.yaw for s in h]); l, w = median([s.l for s in same]), median([s.w for s in same])
        x, y = median([s.fx for s in h]), median([s.fy for s in h])
        faces = [s.away for s in h if s.away is not None]
        if faces:
            ends = [f for f in faces if f[2]]
            if len(ends) * 2 >= len(faces):      # seen from its end: centre is half a length behind the face
                side = math.copysign(1, sum(f[0] * math.cos(yaw) + f[1] * math.sin(yaw) for f in ends))
                x, y = x + side * math.cos(yaw) * l / 2, y + side * math.sin(yaw) * l / 2
            else:
                side = math.copysign(1, sum(-f[0] * math.sin(yaw) + f[1] * math.cos(yaw) for f in faces if not f[2]))
                x, y = x - side * math.sin(yaw) * w / 2, y + side * math.cos(yaw) * w / 2
        return Seen(self.last, x, y, yaw, l, w, median([s.h for s in same]), median([s.z for s in h]),
                    label, 0.0, max(s.p for s in h), self.source)


def register(track, e):
    """Give the track a new identity when its position estimate was corrected."""
    if track.registered is None:
        track.registered = (e.x, e.y); return
    if math.hypot(e.x - track.registered[0], e.y - track.registered[1]) <= REREGISTER_M: return
    recent = [s for s in track.history if track.last - s.t <= AGREE_S]
    older = [s for s in track.history if AGREE_S < track.last - s.t <= 2 * AGREE_S]
    if len(recent) < 3 or len(older) < 3: return
    if math.hypot(median([s.fx for s in recent]) - median([s.fx for s in older]),
                  median([s.fy for s in recent]) - median([s.fy for s in older])) <= AGREE_M:
        track.registered = (e.x, e.y); track.identity += 1


def inside(e, x, y, margin):
    dx, dy = x - e.x, y - e.y
    u, v = dx * math.cos(e.yaw) + dy * math.sin(e.yaw), -dx * math.sin(e.yaw) + dy * math.cos(e.yaw)
    return abs(u) <= e.l / 2 + margin and abs(v) <= e.w / 2 + margin


class Stabilizer:
    def __init__(self):
        self.tracks = []

    def step(self, now, detections, points, ego):
        """detections: [Seen]; points: centres of LiDAR clusters [(x, y)]; ego: (x, y, yaw) or None.
        Returns (passed_through, [(track, estimate)])."""
        if self.tracks and now < max(t.last for t in self.tracks) - 1.0: self.tracks = []   # clock went back
        through = []; used = set()
        for d in sorted(detections, key=lambda s: -s.p):
            if d.label not in VEHICLES:
                through.append(d); continue
            best = None
            for t in self.tracks:
                e = t.estimate().face(t.ref); d.face(t.ref); limit = MERGE_LONG_M if max(d.l, e.l) > 6 else MERGE_M[1]
                gap = min(math.hypot(d.x - e.x, d.y - e.y), math.hypot(d.fx - e.fx, d.fy - e.fy))
                if gap <= limit and (best is None or gap < best[0]): best = (gap, t)
            if best is None:
                t = Track(d.face(ego), ego); self.tracks.append(t); used.add(id(t))
                through.append(d); continue
            t = best[1]; d.face(t.ref)
            if id(t) in used and not t.confirmed: through.append(d)
            if id(t) in used: continue                 # second box on the same vehicle
            used.add(id(t)); t.add(d)
            if not t.confirmed: through.append(d)
        kept = []; alive = []
        for t in self.tracks:
            e = t.estimate(); idle = now - t.last
            if idle > 0.05 and any(inside(e, x, y, 0.7) for x, y in points): t.supported = now
            hidden = False
            if ego is not None:
                dx, dy = e.x - ego[0], e.y - ego[1]
                ahead = dx * math.cos(ego[2]) + dy * math.sin(ego[2])
                hidden = ahead - e.l / 2 < 6.0 and math.hypot(dx, dy) < 25.0
            if not t.confirmed:
                if idle <= KEEP_BLIND_S: alive.append(t)
                continue
            blind = now - t.supported
            if idle <= KEEP_WITH_POINTS_S and blind <= (KEEP_HIDDEN_S if hidden else KEEP_BLIND_S):
                register(t, e); alive.append(t); kept.append((t, e))
        self.tracks = alive
        return through, kept
