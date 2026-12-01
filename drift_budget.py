"""
drift_budget.py — drift budget table + graphs (brief point H): error vs time for
   (1) IMU only   (2) IMU+VIO   (3) +terrain/map matching (TERCOM-style)   (4) +swarm ranging with anchor drones
All with GNSS denied for the whole run (after a short GNSS warm-up so filters start calibrated).
Run:  python drift_budget.py [--out reports]     -> reports/drift_budget.{md,json,png}

MODEL NOTE (honest): navigation.Navigator is a velocity-domain INS/VIO drift model (bias + random walk + white noise),
sensor 'grade' scales those terms (config.SENSOR_GRADE). It is NOT a full strapdown INS (no attitude/accelerometer
double-integration), so 'IMU only' here = a *modelled* poor-grade inertial drift, and absolute numbers depend on the
grade assumptions printed in the report. Use it for relative comparison and for showing bounded-vs-unbounded behaviour.
"""
import argparse
import json
import math
import os
import random

from ursina import Vec3

import navigation
from navigation import update_swarm_navigation
from nav_modes import install
from terrain_match import TerrainMap, MapMatcher
from config import SENSOR_GRADE

T_END = 900.0
DT = 0.25
N = 12
SPEED = (12.0, 5.0)


class _D:
    def __init__(self, i, x, z):
        self.id = i; self.position = Vec3(x, 40, z); self.state = 'flying'; self.gnss_denied = False


def run_case(case, seed=1):
    random.seed(seed)
    navigation.LANDMARKS = []
    grade = {'imu_only': 'imu_only', 'vio': 'vio', 'map': 'vio', 'swarm': 'vio'}[case]
    ds = [_D(i, random.uniform(-30, 30), random.uniform(-30, 30)) for i in range(N)]
    for i, d in enumerate(ds):
        install(d, grade=grade if not (case == 'swarm' and i < 3) else 'tactical', anchor=(case == 'swarm' and i < 3))
        d.nav.s[0], d.nav.s[1] = d.position.x, d.position.z
    tm = TerrainMap(seed=7)
    mms = [MapMatcher(tm) for _ in ds] if case in ('map', 'swarm') else None
    vels = [Vec3(SPEED[0] + random.uniform(-1, 1), 0, SPEED[1] + random.uniform(-1, 1)) for _ in ds]
    warm = 30.0
    t, rows, nxt = 0.0, [], 0.0
    while t < T_END + warm:
        if t >= warm:
            for d in ds:
                d.gnss_denied = True
        for d, v in zip(ds, vels):
            d.position = d.position + v * DT
        links = [(i, j) for i in range(N) for j in range(i + 1, N)
                 if math.hypot(ds[i].position.x - ds[j].position.x, ds[i].position.z - ds[j].position.z) < 150.0] if case == 'swarm' else []
        update_swarm_navigation(ds, DT, links)
        if mms and t >= warm:
            for d, mm in zip(ds, mms):
                mm.step(d.position, Vec3(d.nav.x, 0, d.nav.z), d.nav)
        for d in ds:
            d.estimated_position = Vec3(d.nav.x, d.position.y, d.nav.z)
            d.nav_error = math.hypot(d.nav.x - d.position.x, d.nav.z - d.position.z)
        t += DT
        if t >= nxt and t >= warm:
            nxt += 10.0
            errs = [d.nav_error for d in ds[3:]] if case == 'swarm' else [d.nav_error for d in ds]     # followers (anchors excluded)
            rows.append((round(t - warm, 1), sum(errs) / len(errs), max(errs)))
    return rows


def run_all(seeds=(1, 2, 3)):
    cases = ['imu_only', 'vio', 'map', 'swarm']
    out = {}
    for c in cases:
        runs = [run_case(c, s) for s in seeds]
        out[c] = [(runs[0][k][0], sum(r[k][1] for r in runs) / len(runs), max(r[k][2] for r in runs)) for k in range(len(runs[0]))]
    return out


def table(out):
    marks = [60, 180, 300, 600, 900]
    names = {'imu_only': 'IMU only (poor-grade inertial)', 'vio': 'IMU + VIO / optical flow', 'map': '+ terrain/map matching (TERCOM-style)',
             'swarm': '+ swarm ranging, anchor drones (tactical IMU)'}
    lines = ["| Configuration | " + " | ".join(f"{m} s" for m in marks) + " | worst-case (max drone) @900 s |", "|---|" + "---|" * (len(marks) + 1)]
    for c, rows in out.items():
        d = {round(r[0]): r for r in rows}
        cells = []
        for m in marks:
            k = min(d, key=lambda x: abs(x - m))
            cells.append(f"{d[k][1]:.1f} m")
        lines.append(f"| {names[c]} | " + " | ".join(cells) + f" | {rows[-1][2]:.1f} m |")
    return "\n".join(lines)


def plot(out, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(9, 5))
    lab = {'imu_only': 'IMU only', 'vio': 'IMU+VIO', 'map': '+map matching', 'swarm': '+swarm ranging (anchors)'}
    for c, rows in out.items():
        ax.plot([r[0] for r in rows], [r[1] for r in rows], label=lab[c])
    ax.set_yscale('log'); ax.set_xlabel('time since GNSS loss (s)'); ax.set_ylabel('mean position error (m, log)')
    ax.set_title('Drift budget (GNSS denied) — mean over drones, 3 seeds'); ax.grid(alpha=0.3, which='both'); ax.legend()
    fig.tight_layout(); fig.savefig(path, dpi=110); plt.close(fig)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('--out', default='reports'); a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    out = run_all()
    md = ["# Drift budget (GNSS denied)", "", f"Sensor grade multipliers (config.SENSOR_GRADE): {SENSOR_GRADE}", "",
          f"{N} drones, {T_END:.0f} s denied flight at ~{math.hypot(*SPEED):.0f} m/s, terrain relief ~25 m, altimeter noise 1 m; 3 seeds averaged.", "",
          table(out), "", "![drift](drift_budget.png)", "",
          "**Reading it honestly:** pure inertial/VIO error grows without bound; terrain matching resets it to a bounded floor "
          "(limited by map resolution and altimeter noise, and it needs terrain relief — flat terrain gives no fix); cooperative "
          "ranging with better-sensor anchor drones shrinks it further but anchors themselves also drift unless they get absolute fixes. "
          "Model is a velocity-domain drift model, not a strapdown INS — see module docstring."]
    open(os.path.join(a.out, 'drift_budget.md'), 'w').write("\n".join(md))
    json.dump(out, open(os.path.join(a.out, 'drift_budget.json'), 'w'))
    try:
        plot(out, os.path.join(a.out, 'drift_budget.png'))
    except Exception as e:
        print('plot skipped', e)
    print(table(out))
