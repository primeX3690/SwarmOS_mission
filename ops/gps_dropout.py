"""
ops/gps_dropout.py — 100-drone GPS-dropout + network-cut demonstration (brief point H, 'practical suggestion')
===========================================================================================================
Swarm flies a formation-patrol mission. Mid-flight: GPS + ground/internet link cut (mesh stays — FHSS), later GPS returns.
Reports (a) position error vs time, (b) formation error vs time, (c) mission completion, (d) recovery time after GPS return,
(e) drift budget table: IMU-only / +VIO / +terrain map matching / +swarm ranging (anchors).

Run:  python -m ops.gps_dropout [--n 100] [--out reports]      (100 drones ~ minutes in pure Python)
"""
import argparse
import json
import math
import os
import random
import sys
import time

from ursina import Vec3

import config
from ops.engine import OpsConfig
from ops.headless import make_swarm, tick, nav_error_stats
import navigation


def formation_error(eng, spacing):
    """RMS over drone pairs that are nearest neighbours in the IDEAL grid: |true distance - spacing|."""
    fl = [d for d in eng.alive() if d.state == 'flying']
    if len(fl) < 4:
        return 0.0
    errs = []
    for d in fl:
        near = sorted(fl, key=lambda o: (o.position.x - d.position.x) ** 2 + (o.position.z - d.position.z) ** 2)[1:3]
        for o in near:
            errs.append(abs(math.hypot(o.position.x - d.position.x, o.position.z - d.position.z) - spacing))
    return math.sqrt(sum(e * e for e in errs) / len(errs))


def run_dropout(n=100, t_cut=90.0, t_restore=210.0, t_end=300.0, dt=0.2, seed=1, spacing=10.0, speed=6.0,
                anchors=None, verbose=True, grade='vio'):
    anchors = max(2, n // 10) if anchors is None else anchors
    cfg = OpsConfig(speed=speed, comm_range=38.0, hb=0.5, formation_spacing=spacing, uwb_range=38.0, wp_tol=6.0)
    eng, ds = make_swarm(n, seed=seed, cfg=cfg, anchors=anchors, grade=grade, spacing=spacing * 0.9, wind=True)
    path = [(0, 40), (250, 40), (250, 300), (-150, 300), (-150, 40), (0, 40)]
    eng.upload_mission({'kind': 'formation_patrol', 'path': path, 'speed': speed, 'shape': 'grid', 'spacing': spacing, 'loop': False, 'start_delay': 45.0})
    rows, t, nxt = [], 0.0, 0.0
    cut_done = restore_done = False
    verts = [(p[0], p[1]) for p in path]
    reached = [False] * len(verts)
    t0 = time.time()
    while t < t_end:
        if not cut_done and t >= t_cut:
            eng.cut_gps(True); eng.cut_ground_link(True); eng.uplink_up = False
            cut_done = True
        if cut_done and not restore_done and t >= t_restore:
            eng.cut_gps(False); eng.cut_ground_link(False); eng.uplink_up = True
            restore_done = True
        tick(eng, dt)
        t += dt
        fl = [d for d in eng.alive() if d.state == 'flying']
        if fl:
            cx = sum(d.position.x for d in fl) / len(fl); cz = sum(d.position.z for d in fl) / len(fl)
            for i, v in enumerate(verts):
                if math.hypot(cx - v[0], cz - v[1]) < 25.0 + spacing * 3:
                    reached[i] = True
        if t >= nxt:
            nxt += 2.0
            me, mx = nav_error_stats(eng)
            rows.append({'t': round(t, 1), 'mean_err': me, 'max_err': mx, 'form_err': formation_error(eng, spacing),
                         'airborne': len(fl), 'gps_on': not eng.cut_gps_all,
                         'mission_done': sum(reached) / len(verts)})
            if verbose and int(t) % 20 == 0:
                print(f"t={t:5.0f}s err mean {me:5.2f} max {mx:5.2f}  form {rows[-1]['form_err']:5.2f}  done {rows[-1]['mission_done']:.0%}  "
                      f"[{time.time() - t0:.0f}s wall]", flush=True)
    pre = [r['mean_err'] for r in rows if t_cut - 30 <= r['t'] < t_cut]
    base = max(sum(pre) / max(len(pre), 1), 0.05)
    peak = max(r['mean_err'] for r in rows if t_cut <= r['t'] < t_restore + 1)
    peak_max = max(r['max_err'] for r in rows if t_cut <= r['t'] < t_restore + 1)
    rec = None
    for r in rows:
        if r['t'] > t_restore and r['mean_err'] <= max(2.0 * base, 0.3):
            rec = r['t'] - t_restore
            break
    summary = {'n': n, 'collisions': eng.stats['collisions'], 'collision_times': sorted(set(eng.stats.get('collision_t', [])))[:12], 'min_separation_m': round(eng.stats['min_sep'], 2),
               'baseline_err_m': round(base, 3), 'peak_mean_err_m': round(peak, 2), 'peak_max_err_m': round(peak_max, 2),
               'mission_completion': rows[-1]['mission_done'], 'recovery_time_s': rec, 'airborne_end': rows[-1]['airborne'],
               'formation_err_before_cut_m': round(sum(r['form_err'] for r in rows if t_cut - 30 <= r['t'] < t_cut) / max(1, len(pre)), 2),
               'formation_err_during_denial_m': round(sum(r['form_err'] for r in rows if t_cut + 30 <= r['t'] < t_restore) / max(1, len([r for r in rows if t_cut + 30 <= r['t'] < t_restore])), 2),
               'wall_s': round(time.time() - t0, 1)}
    return rows, summary


def plot_dropout(rows, summary, t_cut, t_restore, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(3, 1, figsize=(9, 9), sharex=True)
    t = [r['t'] for r in rows]
    ax[0].plot(t, [r['mean_err'] for r in rows], label='mean'); ax[0].plot(t, [r['max_err'] for r in rows], label='max')
    ax[0].set_ylabel('position error (m)'); ax[0].legend(); ax[0].set_title(f"{summary['n']}-drone GPS+network dropout (cut {t_cut:.0f}s → restore {t_restore:.0f}s)")
    ax[1].plot(t, [r['form_err'] for r in rows], color='tab:green'); ax[1].set_ylabel('formation error RMS (m)')
    ax[2].plot(t, [r['mission_done'] * 100 for r in rows], color='tab:red'); ax[2].set_ylabel('mission waypoints reached (%)'); ax[2].set_xlabel('time (s)')
    for a in ax:
        a.axvspan(t_cut, t_restore, color='grey', alpha=0.15); a.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(path, dpi=110); plt.close(fig)


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--n', type=int, default=100)
    ap.add_argument('--out', default='reports')
    ap.add_argument('--t_end', type=float, default=300.0)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    rows, summ = run_dropout(n=a.n, t_end=a.t_end)
    print(json.dumps(summ, indent=2))
    json.dump({'summary': summ, 'rows': rows}, open(os.path.join(a.out, f'gps_dropout_{a.n}.json'), 'w'))
    try:
        plot_dropout(rows, summ, 90.0, 210.0, os.path.join(a.out, f'gps_dropout_{a.n}.png'))
    except Exception as e:
        print('plot skipped:', e)
