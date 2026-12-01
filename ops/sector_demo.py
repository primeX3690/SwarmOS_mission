"""
ops/sector_demo.py — sector-aware helpers shared by the Ursina F8 key and `python -m ops.headless`.

Kaam: (1) plugin ke apne anomaly_kinds me se kind chunna, (2) anomaly ko mission ki apni geometry
(corridor polyline / area rect) par rakhna taaki drone sach me uske upar se guzre.
Is file me kisi sector ya group ka naam hard-code nahi hai (build leak-scan safe).
"""
import math
import random


def pick_kind(spec, i):
    """i-th F8 press -> plugin ke anomaly_kinds me round-robin. Plugin/kinds na ho to 'intruder'."""
    kinds = tuple(getattr(spec, 'anomaly_kinds', ()) or ())
    return kinds[i % len(kinds)] if kinds else 'intruder'


def anomaly_spot(mission, extent=14.0, rng=random, jitter=0.5):
    """(x, z) mission geometry par: corridor/path => centre-line par, area => rect ke andar (10% margin).
    Mission na ho to purana behaviour: +-extent ka random box."""
    if mission:
        pl = mission.get('polyline') or mission.get('path')
        if pl and len(pl) >= 2:
            segs = [(pl[i], pl[i + 1]) for i in range(len(pl) - 1)]
            lens = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in segs]
            total = sum(lens)
            if total > 0:
                r = rng.uniform(0.0, total)
                for i, ((a, b), n) in enumerate(zip(segs, lens)):
                    if r <= n or i == len(segs) - 1:
                        f = min(1.0, r / n) if n else 0.0
                        return (a[0] + (b[0] - a[0]) * f + rng.gauss(0, jitter),
                                a[1] + (b[1] - a[1]) * f + rng.gauss(0, jitter))
                    r -= n
        rect = mission.get('rect')
        if rect:
            x0, z0, x1, z1 = rect
            mx, mz = 0.1 * abs(x1 - x0), 0.1 * abs(z1 - z0)
            return (rng.uniform(min(x0, x1) + mx, max(x0, x1) - mx),
                    rng.uniform(min(z0, z1) + mz, max(z0, z1) - mz))
    return (rng.uniform(-extent, extent), rng.uniform(-extent, extent))
