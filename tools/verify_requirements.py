"""
tools/verify_requirements.py — machine check of the 14-point product brief (docs/REQUIREMENTS_TRACE.md). Every row RUNS something: a
simulation, a calculation, a test module or a measured report — it does not just grep for file names.

    python tools/verify_requirements.py            # fast (~1-2 min): live checks + reads reports/*.json produced by the benchmark tools
    python tools/verify_requirements.py --regen    # also regenerates attrition / mesh / dashboard reports first (slow, ~6 min)
Writes reports/REQUIREMENTS_STATUS.md and exits non-zero if any row fails.
"""
import json, os, subprocess, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
STUB = os.path.join(ROOT, 'tests', 'ursina_stub')
if os.path.isdir(STUB) and STUB not in sys.path:
    sys.path.insert(0, STUB)
ROWS = []


def check(n, title):
    def deco(fn):
        t = time.time()
        try:
            ok, detail = fn()
        except Exception as e:                       # a crash is a FAIL with the reason, never a silent pass
            ok, detail = False, f"{type(e).__name__}: {e}"
        ROWS.append((n, title, ok, detail, round(time.time() - t, 1)))
        return fn
    return deco


def tests(*mods):
    env = dict(os.environ, PYTHONPATH=STUB)
    out = []
    for m in mods:
        r = subprocess.run([sys.executable, os.path.join(ROOT, 'tests', 'run_all.py'), m], capture_output=True, text=True, timeout=280, cwd=ROOT, env=env)
        out.append((m, 'ALL TESTS PASSED' in r.stdout))
    return all(o for _, o in out), ', '.join(f"{m}:{'PASS' if o else 'FAIL'}" for m, o in out)


def report(name):
    p = os.path.join(ROOT, 'reports', name)
    return json.load(open(p)) if os.path.exists(p) else None


def mission(n=6, secs=200, **kw):
    from ops.headless import make_swarm, run
    from ops.engine import OpsConfig
    cfg = OpsConfig(speed=8.0, home_latlon=(26.7606, 83.3732), **kw.pop('cfg', {}))
    eng, ds = make_swarm(n, reserves=kw.pop('reserves', 1), seed=kw.pop('seed', 2), cfg=cfg, time_scale=2.0)
    return eng, ds, run


if '--regen' in sys.argv:
    env = dict(os.environ, PYTHONPATH=STUB)
    for cmd in (['tools/attrition_benchmark.py', 'standard'], ['tools/attrition_benchmark.py', 'fast'], ['tools/mesh_benchmark.py'], ['-m', 'ops.dashboard']):
        subprocess.run([sys.executable] + cmd, cwd=ROOT, env=env, timeout=290, capture_output=True)


@check(1, 'Endurance / capacity / battery life / range / runtime / speed / payload for every airframe')
def _():
    import endurance as E
    rows = []
    for k, f in E.CATALOG.items():
        for pl in (0.0, f.payload_max):
            p = E.performance(f, payload_kg=pl)
            assert p['max_endurance_min'] > 0 and p['max_range_km'] > 0 and p['v_best_endurance'] > 0
            rows.append((k, pl, p['lift_ok'], p['max_endurance_min'], p['max_range_km']))
    sq = E.performance(E.CATALOG['small_quad'], payload_kg=0.4)
    return True, f"{len(rows)} airframe/payload cases; small quad @0.4 kg: {sq['max_endurance_min']:.1f} min, {sq['max_range_km']:.1f} km, best speed {sq['v_best_endurance']:.1f} m/s"


@check(2, 'Fully autonomous mission from one start command: scan/patrol/spray -> alert + photo + exact GPS, no stick input')
def _():
    eng, ds, run = mission()
    eng.spawn_anomaly((15.0, 10.0), kind='crack')
    eng.upload_mission({'kind': 'area_coverage', 'rect': [-50, -50, 50, 50], 'n_strips': 6, 'swath': 12.0})
    run(eng, 250)
    a = [x for x in eng.alerts if 'ANOMALY' in x[1]]
    d, t = eng.tasks_progress()
    from ops import spray as SP
    from ops.headless import make_swarm
    field = [(-60, -40), (40, -40), (40, 0), (0, 0), (0, 40), (-60, 40)]
    e2, _ = make_swarm(6, reserves=3, seed=3, time_scale=2.0)
    e2.upload_mission(SP.make_spray_mission(field, 6, 3.0, 20.0))
    run(e2, 400)
    rp = e2.spray_cov.report(20.0)
    ok = d == t and a and 'Photo Captured' in a[0][1] and 'GPS: 26.' in a[0][1] and rp['covered_pct'] >= 85 and rp['oversprayed_outside_m2'] == 0
    return ok, f"mission {d}/{t}, alert '{a[0][1][:90]}...'; spraying: {rp['covered_pct']}% covered, {rp['oversprayed_outside_m2']} m2 outside field"


@check(3, 'Live alert with HD photo + GPS over the uplink (ONLINE mode): evidence delivered and hash-verified at command centre')
def _():
    eng, ds, run = mission()
    eng.online_mode = 'ONLINE'
    eng.spawn_anomaly((10.0, 10.0), kind='crack')
    eng.upload_mission({'kind': 'area_coverage', 'rect': [-40, -40, 40, 40], 'n_strips': 6, 'swath': 12.0})
    run(eng, 250)
    n = len(eng.operator_inbox.complete_items)
    return n >= 1 and not eng.operator_inbox.rejected, f"{n} evidence items delivered & sha-256 verified, {len(eng.operator_inbox.rejected)} rejected"


@check(4, 'Swarm: area splitting + automatic backup (relief drone takes over on low battery / fault)')
def _():
    eng, ds, run = mission(n=8, reserves=2)
    eng.upload_mission({'kind': 'area_coverage', 'rect': [-80, -60, 80, 60], 'n_strips': 8, 'swath': 15.0})
    for _t in range(1):
        run(eng, 40)
    for d in [x for x in ds if x.state == 'flying' and eng.agents[str(x.id)].my][:2]:
        d.battery = 20.0
    run(eng, 260)
    ev = [e[2].split('|')[0] for e in eng.events]
    d, t = eng.tasks_progress()
    return d == t and ev.count('BATTERY_ROTATE') >= 1, f"mission {d}/{t}, battery rotations {ev.count('BATTERY_ROTATE')}, collisions {eng.stats['collisions']}"


@check(5, 'Online / Offline / Auto-switch modes (offline P2P mesh first, internet bolt-on)')
def _():
    res = {}
    for mode in ('OFFLINE', 'ONLINE', 'AUTO'):
        eng, ds, run = mission(seed=3)
        eng.online_mode = mode
        eng.upload_mission({'kind': 'area_coverage', 'rect': [-40, -40, 40, 40], 'n_strips': 6, 'swath': 12.0})
        if mode == 'OFFLINE':
            run(eng, 10)
            eng.cut_ground_link(True)                 # operator link lost after launch: P2P mesh must carry the mission
        run(eng, 220)
        d, t = eng.tasks_progress()
        res[mode] = f"{d}/{t}"
    return all(v.split('/')[0] == v.split('/')[1] for v in res.values()), f"mission completion per mode: {res}"


@check(6, 'Sensor inputs -> decisions defined (optical flow, IMU, UWB ...) and wired into code')
def _():
    import navigation, nav_modes
    from hw import vision
    doc = open(os.path.join(ROOT, 'docs', 'DATA_AND_DECISIONS.md'), encoding='utf-8').read()
    need = ('optical flow', 'IMU', 'UWB', 'barometer', 'GNSS', 'camera', 'thermal', 'heartbeat')
    miss = [w for w in need if w.lower() not in doc.lower()]
    return not miss and hasattr(vision, 'OpticalFlowOdometry') and hasattr(navigation, 'Navigator'), f"docs/DATA_AND_DECISIONS.md covers {len(need) - len(miss)}/{len(need)} sensor classes; modules: Navigator, OpticalFlowOdometry"


@check(7, 'GPS-denied navigation + jammer resistance + spoofing resistance (+ endurance table)')
def _():
    ok, d = tests('navigation', 'nav_modes', 'spectrum')
    return ok, d


@check(8, 'Object detection: YOLOv8 hook, CNN (trained + signed), classical CV (optical flow, motion)')
def _():
    sys.path.insert(0, os.path.join(ROOT, 'tools'))
    import train_demo_cnn as T, custom_ai as C
    from hw import vision
    pkg, ident, acc = T.build()
    ring = C.Keyring()
    ring.trust('swarmos-vendor', ident.public_key)
    where, _ = C.AIRuntime('d', 'small_quad', ring, 'demo').load(pkg)
    ok_t, d_t = tests('hw_layer')
    return acc >= 0.95 and where == 'onboard' and 'yolo' in C.RUNNERS and 'cnn' in C.RUNNERS and hasattr(vision, 'MotionDetector') and ok_t, \
        f"CNN held-out accuracy {acc:.3f} ({pkg.manifest.mflops} MFLOPs, loads onboard); runners {sorted(C.RUNNERS)}; {d_t}"


@check(9, 'Attrition: 20 drones, 6 destroyed -> survivors re-own every orphaned task in < 1 s and finish the mission')
def _():
    r = report('attrition_20_kill6.json')
    if not r:
        return False, 'run tools/attrition_benchmark.py (or --regen)'
    tr = r['standard']['trials']
    worst = max(x['reassign_max_s'] for x in tr)
    ok = worst < 1.0 and all(x['mission_complete'] and x['reassigned'] == x['orphan_tasks'] and x['collisions'] == 0 for x in tr)
    return ok, f"standard preset: worst reassign {worst:.2f} s, detect {max(x['detect_max_s'] for x in tr):.2f} s, {sum(x['mission_complete'] for x in tr)}/{len(tr)} missions completed with 14 drones"


@check(10, '100-drone infrastructure-less mesh: measured routing latency / delivery / airtime')
def _():
    r = report('mesh_100.json')
    if not r:
        return False, 'run tools/mesh_benchmark.py'
    w = r['radios']['wifi_adhoc_6Mbps']
    ok = w['mpr']['transmissions_per_msg'] < 0.5 * w['naive']['transmissions_per_msg'] and w['mpr2']['delivery_pct'] >= 97 and w['unicast_linkstate']['delivery_pct'] >= 99
    return ok, f"{r['nodes']} nodes: MPR flood {w['mpr']['transmissions_per_msg']} tx/msg vs naive {w['naive']['transmissions_per_msg']}; mpr x2 delivery {w['mpr2']['delivery_pct']}%, last-node {w['mpr2']['last_node_latency_ms_mean']} ms; unicast {w['unicast_linkstate']['latency_ms_mean']} ms"


@check(11, 'Demonstrator dashboard: 8-10 drones, surveillance, comm failure, anomalies, battery failure, auto recovery in one view')
def _():
    p = os.path.join(ROOT, 'reports', 'dashboard.html')
    if not os.path.exists(p):
        return False, 'run python -m ops.dashboard'
    html = open(p, encoding='utf-8').read()
    must = ('COMM FAILURE', 'BATTERY FAILURE', 'DESTROYED', 'COMPROMISED', 'THREAT')
    k = json.loads(html.split('const D=')[1].split(';\n')[0].replace('<\\/', '</'))['kpis']
    ok = all(m in html for m in must) and k['mission_pct'] == 100 and k['detected'] >= 6 and k['collisions'] == 0
    return ok, f"reports/dashboard.html: mission {k['mission_pct']}%, anomalies {k['detected']}/{k['planted']}, rotations {k['rotations']}, loss detected {k['loss_detect_s']} s, ledger {k['ledger']}"


@check(12, 'Target applications mapped to runnable plugins (border/infra, ISR, base monitoring, SAR, disaster, critical infrastructure)')
def _():
    import plugins, re
    doc = open(os.path.join(ROOT, 'docs', 'TARGET_APPLICATIONS.md'), encoding='utf-8').read()
    ids = set(re.findall(r'`((?:civil|def)\.[a-z_]+)`', doc))
    found = set(plugins.discover('FULL'))
    return ids and ids <= found and len(ids) >= 6, f"{len(ids)} plugin ids referenced, all resolve: {sorted(ids)}"


@check(13, 'Search & rescue: thermal search, coordinated scan, comm-loss continuity, damage photos, situation record, tamper-evident evidence')
def _():
    from ops import sitrep
    import copy
    from hw import thermal
    eng, ds, run = mission(n=8, reserves=1)
    import plugins
    spec = plugins.discover('FULL')['civil.sar']
    m = spec.mission(n_drones=8)
    eng.detector = thermal.engine_detector(eng, seed=1)
    for p, k in (((20.0, 20.0), 'survivor'), ((-40.0, 10.0), 'survivor'), ((5.0, -45.0), 'heat_signature')):
        eng.spawn_anomaly(p, kind=k)
    eng.upload_mission(dict(m))
    eng.cut_ground_link(True)                       # communication loss during the whole sweep
    run(eng, 330)
    rep = sitrep.build(eng, 'SAR check')
    bad = copy.deepcopy(rep)
    bad['findings'][0]['loc_m'] = [0, 0] if bad['findings'] else None
    d, t = eng.tasks_progress()
    ok = d == t and len(rep['findings']) == 3 and sitrep.verify(rep)[0] and not sitrep.verify(bad)[0] and eng.detector.stats['hits'] >= 3
    return ok, f"comm-cut sweep {d}/{t}; thermal confirmed {eng.detector.stats['hits']} finds (false alarms {eng.detector.stats['false_alarms']}); signed situation report verifies, edited copy rejected"


@check(14, 'Hardware agnostic: nano (0.25 kg) ... heavy-lift 25-50 kg payload, same software, derived limits')
def _():
    from hw import airframe_profile as AP
    rows = AP.catalog_table()
    heavy = AP.derive('heavy_lift', payload_kg=25.0)
    nano = AP.derive('nano')
    ok_t, d_t = tests('requirements_v43')
    return heavy['lift_ok'] and heavy['sep_radius_m'] > 3 * nano['sep_radius_m'] and ok_t, \
        f"{len(rows)} airframe/payload profiles; 25 kg payload on heavy-lift: {heavy['endurance_min']} min, sep {heavy['sep_radius_m']} m (nano {nano['sep_radius_m']} m); {d_t}"


def main():
    ROWS.sort()
    L = ["# Requirement status (generated by tools/verify_requirements.py)\n", "| # | Requirement | Result | Evidence (measured) | s |", "|---|---|---|---|---|"]
    for n, title, ok, detail, s in ROWS:
        L.append(f"| {n} | {title} | {'PASS' if ok else '**FAIL**'} | {detail} | {s} |")
    L.append(f"\n**{sum(1 for r in ROWS if r[2])}/{len(ROWS)} PASS.** Simulation evidence only; see docs/REQUIREMENTS_TRACE.md section 'What this does NOT prove' for hardware limits.")
    os.makedirs(os.path.join(ROOT, 'reports'), exist_ok=True)
    open(os.path.join(ROOT, 'reports', 'REQUIREMENTS_STATUS.md'), 'w', encoding='utf-8').write("\n".join(L) + "\n")
    for n, title, ok, detail, s in ROWS:
        print(f"[{'PASS' if ok else 'FAIL'}] {n:>2} {title[:70]:<70} {detail[:140]}")
    sys.exit(0 if all(r[2] for r in ROWS) else 1)


main()
