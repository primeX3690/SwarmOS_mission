"""ops/tasks.py — Task model + deterministic splitters (every drone computes the SAME tasks from the signed mission)."""
import math
from dataclasses import dataclass, field


@dataclass
class Task:
    id: str
    kind: str                      # 'strip' | 'segment' | 'shadow' | 'relay'
    waypoints: list = field(default_factory=list)      # [(x, z), ...]
    priority: int = 0              # roles (threat shadow) preempt coverage
    meta: dict = field(default_factory=dict)

    def start(self):
        return self.waypoints[0] if self.waypoints else (0.0, 0.0)


def survey_rows(x0, x1, swath, overlap=0.0):
    """Row centre-lines (x) for the WHOLE rect. overlap == 0: rows `swath` apart (legacy). overlap > 0 (survey side-lap, e.g. 0.3):
    pitch = swath*(1-overlap), rows spread evenly, and the outer rows are pushed out by a boundary buffer e = overlap*swath/2 so
    the rect edge has the same safety margin as the gaps between rows (adjacent footprints overlap -> nav drift / wind / sampling
    cannot open an uncovered gap, neither between rows nor at the border)."""
    width = x1 - x0
    if overlap <= 0.0:
        n = max(1, int(math.ceil(width / swath)))
        return [min(x1 - swath / 2, x0 + swath / 2 + r * swath) if n > 1 else (x0 + x1) / 2 for r in range(n)]
    ov = min(overlap, 0.9)
    e = ov * swath / 2.0
    lo, hi = x0 + swath / 2 - e, x1 - swath / 2 + e
    if hi - lo <= 1e-9:
        return [(x0 + x1) / 2]
    pitch = swath * (1.0 - ov)
    n = int(math.ceil((hi - lo) / pitch)) + 1
    return [lo + k * (hi - lo) / (n - 1) for k in range(n)]


def _serpentine(xs, z0, z1):
    wps = []
    for r, x in enumerate(xs):
        a, b = (z0, z1) if r % 2 == 0 else (z1, z0)
        wps += [(x, a), (x, b)]
    return wps


def lawnmower(x0, z0, x1, z1, swath, along='z', overlap=0.0):
    """Boustrophedon waypoints covering one rect (see survey_rows for the row layout)."""
    e = min(overlap, 0.9) * swath / 2.0 if overlap > 0 else 0.0
    return _serpentine(survey_rows(x0, x1, swath, overlap), z0 - e, z1 + e)


def split_area(rect, n_strips, swath, overlap=0.0):
    """rect=(x0,z0,x1,z1) -> 'strip' tasks with lawnmower waypoints. Deterministic (every drone computes the same plan).
    overlap == 0: n equal-width strips, each swept on its own (legacy).
    overlap > 0 : rows are laid out ONCE over the whole rect with uniform side-lap, then dealt to the strips as contiguous
                  groups -> no un-overlapped seam between two drones' strips. (<= n_strips tasks if rows < n_strips.)"""
    x0, z0, x1, z1 = rect
    if overlap <= 0.0:
        w = (x1 - x0) / n_strips
        return [Task(f"strip-{i}", 'strip', lawnmower(x0 + i * w, z0, x0 + (i + 1) * w, z1, swath))
                for i in range(n_strips)]
    e = min(overlap, 0.9) * swath / 2.0
    xs = survey_rows(x0, x1, swath, overlap)
    n = min(n_strips, len(xs))
    groups = [[] for _ in range(n)]
    for k, x in enumerate(xs):
        groups[k * n // len(xs)].append(x)
    return [Task(f"strip-{i}", 'strip', _serpentine(g, z0 - e, z1 + e)) for i, g in enumerate(groups)]


def _row_intervals(poly, x, min_len=1.0):
    """Intersections of the vertical line at x with polygon `poly` -> [(z_a, z_b), ...] (even-odd rule, handles concave fields)."""
    zs = []
    n = len(poly)
    for i in range(n):
        (x1, z1), (x2, z2) = poly[i], poly[(i + 1) % n]
        if (x1 > x) != (x2 > x):
            zs.append(z1 + (x - x1) * (z2 - z1) / (x2 - x1))
    zs.sort()
    return [(zs[k], zs[k + 1]) for k in range(0, len(zs) - 1, 2) if zs[k + 1] - zs[k] >= min_len]


def split_polygon(polygon, n_strips, swath, overlap=0.0, inset=0.0, runin=0.0):
    """Coverage of an arbitrary field polygon: rows over its bbox, each row CLIPPED to the polygon (no flying/spraying outside the
    owner's boundary), contiguous row groups per drone. Task.meta['leg_on'][k] = True when the leg ARRIVING at waypoint k is a
    working leg (spray / sensing on); transit legs between row intervals are False.
    runin > 0: each row is extended by `runin` m before and after the field boundary (headland run-in / run-out) so the drone is
    aligned on the row line BEFORE the valve may open; spraying itself stays clipped to the polygon."""
    poly = [tuple(p) for p in polygon]
    xs_poly = [p[0] for p in poly]
    rows = survey_rows(min(xs_poly), max(xs_poly), swath, overlap)
    clipped = []
    for r, x in enumerate(rows):
        iv = _row_intervals(poly, x)
        if not iv:
            continue
        iv = [(a + inset, b - inset) for a, b in iv if b - a > 2 * inset + 0.5]
        if r % 2 == 1:
            iv = [(b, a) for a, b in reversed(iv)]
        clipped.append((x, iv))
    n = max(1, min(n_strips, len(clipped)))
    groups = [[] for _ in range(n)]
    for k, row in enumerate(clipped):
        groups[k * n // len(clipped)].append(row)
    tasks = []
    for i, g in enumerate(groups):
        wps, on = [], []
        for x, iv in g:
            for a, b in iv:
                sg = 1.0 if b >= a else -1.0
                wps += [(x, a - sg * runin), (x, b + sg * runin)]
                on += [False, True]
        tasks.append(Task(f"strip-{i}", 'strip', wps, meta={'leg_on': on}))
    return tasks


def polyline_length(pts):
    return sum(math.dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1))


def point_along(pts, s):
    """Point at arc-length s on polyline (clamped)."""
    for i in range(len(pts) - 1):
        L = math.dist(pts[i], pts[i + 1])
        if s <= L or i == len(pts) - 2:
            f = min(1.0, s / L) if L > 0 else 0.0
            return (pts[i][0] + f * (pts[i + 1][0] - pts[i][0]), pts[i][1] + f * (pts[i + 1][1] - pts[i][1]))
        s -= L
    return pts[-1]


def split_corridor(polyline, n_seg, passes=2, step=None):
    """Railway / power line / pipeline / perimeter: split by arc length into n segments, each patrolled `passes` times
    (out, back, out...). Perimeter: pass a closed polyline."""
    total = polyline_length(polyline)
    seg = total / n_seg
    step = step or max(seg / 4, 1.0)
    tasks = []
    for i in range(n_seg):
        k = max(2, int(seg / step) + 1)
        pts = [point_along(polyline, i * seg + seg * j / (k - 1)) for j in range(k)]
        wps = []
        for p in range(passes):
            wps += pts if p % 2 == 0 else pts[::-1]
        tasks.append(Task(f"seg-{i}", 'segment', wps))
    return tasks


def patrol_leader(path, speed, t, loop=True):
    """Virtual leader position on `path` (list of (x,z)) at time t — pure function of mission clock."""
    closed = path + [path[0]] if loop else path
    L = polyline_length(closed)
    s = (speed * t) % L if loop else min(speed * t, L)
    p = point_along(closed, s)
    la = 25.0                                               # heading from +-25 m chord: formation turns smoothly (no slot teleport at corners)
    a = point_along(closed, max(s - la, 0.0)) if loop is False else point_along(closed, (s - la) % L)
    q = point_along(closed, min(s + la, L)) if loop is False else point_along(closed, (s + la) % L)
    heading = math.atan2(q[1] - a[1], q[0] - a[0])
    return p, heading, s >= L - 1e-9 and not loop


def formation_slot(shape, rank, n, spacing):
    """Offset (forward, lateral) in leader frame for slot `rank` of `n`."""
    if shape == 'v':
        k = (rank + 1) // 2
        return (-k * spacing, (1 if rank % 2 else -1) * k * spacing * 0.8) if rank else (0.0, 0.0)
    if shape == 'circle':
        r = max(spacing, spacing * n / (2 * math.pi))
        a = 2 * math.pi * rank / max(n, 1)
        return (r * math.cos(a), r * math.sin(a))
    cols = max(1, math.ceil(math.sqrt(n)))                       # grid
    rows = math.ceil(n / cols)
    return (-(rank // cols - (rows - 1) / 2) * spacing, (rank % cols - (cols - 1) / 2) * spacing)
