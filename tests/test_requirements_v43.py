"""v4.3 additions: thermal search, airframe scaling (nano..25 kg+), 100-node mesh routing, attrition latency, situation report, dashboard."""
import copy, json, math, os, random, statistics, sys, tempfile
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, '..')); sys.path.insert(0, os.path.join(HERE, '..', 'tools'))
from hw import thermal as TH
from hw import airframe_profile as AP
from ops import meshroute as M, sitrep
from ops.headless import make_swarm, run


def test_thermal_detects_person_sized_heat_and_rejects_big_decoys_with_good_geolocation():
    cam, rng, alt = TH.ThermalCamera(), np.random.default_rng(5), 30.0
    g, hits, err, false_blobs = cam.gsd(alt), 0, [], 0
    for _ in range(60):
        person = {'pos': (3.0, 2.0), 'dT': 7.0, 'size_m': (0.6, 0.5)}
        decoys = [{'pos': (-5.0, -3.0), 'dT': 3.5, 'size_m': (3.0, 2.5)}, {'pos': (6.0, -4.0), 'dT': 20.0, 'size_m': (4.0, 1.8)}]
        dets = TH.detect(cam.render((0, 0), alt, 0.3, [person] + decoys, rng), g)
        ok = [d for d in dets if math.dist(TH.pixel_to_world(d, cam, (0, 0), alt, 0.3), person['pos']) < 2.0]
        hits += bool(ok)
        false_blobs += len(dets) - len(ok)
        if ok:
            err.append(math.dist(TH.pixel_to_world(ok[0], cam, (0, 0), alt, 0.3), person['pos']))
    assert hits >= 57 and false_blobs / 60 < 0.5 and statistics.mean(err) < 0.6
    assert not any(TH.detect(cam.render((0, 0), alt, 0.0, [], rng), g) for _ in range(40))      # no hallucinations on an empty scene


def test_thermal_engine_detector_needs_persistence_and_passes_non_thermal_kinds():
    eng, ds = make_swarm(3, seed=1)
    det = TH.engine_detector(eng, persist=2, seed=3)
    ag = eng.agents[str(ds[0].id)]
    ds[0].position.x, ds[0].position.z = 10.0, 10.0
    ds[0].velocity.x = ds[0].velocity.z = 0.0
    an = {'id': 'A1', 'kind': 'survivor', 'pos': (10.5, 10.5)}
    first = det(ag, an)
    seconds = [det(ag, an) for _ in range(3)]
    assert first is False and any(seconds)                                   # one frame is not enough, persistence confirms
    assert det(ag, {'id': 'A2', 'kind': 'crack', 'pos': (0, 0)}) is True     # non-thermal kinds are untouched


def test_airframe_scaling_is_monotonic_and_covers_25kg_plus_payload():
    nano, small, heavy = (AP.derive(k) for k in ('nano', 'small_quad', 'heavy_lift'))
    assert nano['sep_radius_m'] <= small['sep_radius_m'] < heavy['sep_radius_m']
    assert nano['wp_tol_m'] <= heavy['wp_tol_m'] and heavy['span_m'] > small['span_m'] > nano['span_m']
    h25 = AP.derive('heavy_lift', payload_kg=25.0)
    assert h25['lift_ok'] and h25['endurance_min'] > 10
    assert AP.flight_limits_for('heavy_lift', 25.0)['rth_pct'] > AP.flight_limits_for('nano')['rth_pct']
    assert AP.ops_config_for('heavy_lift', 25.0).sep_radius > AP.ops_config_for('nano').sep_radius


def test_same_swarm_software_flies_a_25kg_class_airframe():
    cfg = AP.ops_config_for('heavy_lift', payload_kg=25.0, altitude_m=60.0)
    eng, ds = make_swarm(5, reserves=1, seed=2, frame='heavy_lift', cruise=cfg.speed, cfg=cfg, time_scale=4.0)
    eng.upload_mission({'kind': 'area_coverage', 'rect': [-200, -150, 200, 150], 'n_strips': 5, 'swath': cfg.swath})
    run(eng, 600)
    d, t = eng.tasks_progress()
    assert d == t and eng.stats['collisions'] == 0


def test_mpr_selection_covers_two_hop_and_mpr_flood_beats_naive_airtime():
    pos, nb = M.random_geometric_graph(100, 2000.0, 400.0, seed=1)
    assert M.is_connected(nb)
    mprs = {i: M.select_mprs(i, nb) for i in range(100)}
    for i in range(0, 100, 7):
        two = set(k for j in nb[i] for k in nb[j]) - set(nb[i]) - {i}
        assert two <= set(k for j in mprs[i] for k in nb[j])                        # every 2-hop neighbour is reachable via an MPR
    sim = lambda s: M.RadioSim(nb, 6e6, 0.002, seed=s)
    naive = [sim(s).flood(s, 256, 'naive', mprs) for s in range(8)]
    mpr2 = [sim(s).flood(s, 256, 'mpr2', mprs) for s in range(8)]
    assert statistics.mean(t for _, t in mpr2) < 0.9 * statistics.mean(t for _, t in naive)
    assert statistics.mean(len(r) for r, _ in mpr2) / 100 >= 0.95
    mpr1 = [sim(s).flood(s, 256, 'mpr', mprs) for s in range(8)]
    assert statistics.mean(t for _, t in mpr1) < 0.6 * statistics.mean(t for _, t in naive)
    path = M.shortest_path(0, 57, nb)
    assert path[0] == 0 and path[-1] == 57 and all(b in nb[a] for a, b in zip(path, path[1:]))


def test_attrition_reorganises_in_under_one_second_and_mission_still_completes():
    import attrition_benchmark as A
    r = A.trial(1, 'standard', n=10, kill=3, t_kill=30.0, rect=(-100, -80, 100, 80), swath=20.0, t_max=500.0)
    assert r['killed'] == 3 and r['orphan_tasks'] >= 1 and r['reassigned'] == r['orphan_tasks']
    assert r['reassign_max_s'] is not None and r['reassign_max_s'] < 1.0
    assert r['mission_complete'] and r['collisions'] == 0


def test_situation_report_is_signed_and_any_edit_is_detected():
    eng, ds = make_swarm(4, reserves=1, seed=2)
    for p in [(10, 10), (-20, 15)]:
        eng.spawn_anomaly(p, kind='crack')
    eng.upload_mission({'kind': 'area_coverage', 'rect': [-40, -40, 40, 40], 'n_strips': 4, 'swath': 12.0})
    run(eng, 200)
    rep = json.loads(json.dumps(sitrep.build(eng)))
    assert len(rep['findings']) >= 1 and sitrep.verify(rep) == (True, 'ok')
    bad = copy.deepcopy(rep)
    bad['findings'][0]['loc_m'] = [0.0, 0.0]
    assert sitrep.verify(bad)[0] is False
    bad2 = copy.deepcopy(rep)
    bad2['ledger']['status'] = 'FORGED'
    assert sitrep.verify(bad2)[0] is False
    assert '## Findings' in sitrep.to_markdown(rep)


def test_dashboard_records_the_required_incidents_and_renders_one_offline_file():
    from ops import dashboard
    data, rep = dashboard.record(drones=8, reserves=2, seed=3, seconds=130)
    labels = ' | '.join(i['label'] for i in data['incidents'])
    for must in ('COMM FAILURE', 'BATTERY FAILURE', 'DESTROYED', 'COMPROMISED', 'FORGED'):
        assert must in labels
    assert len(data['frames']) > 100 and data['kpis']['detected'] >= 1
    with tempfile.TemporaryDirectory() as td:
        p = dashboard.render(data, os.path.join(td, 'd.html'))
        html = open(p, encoding='utf-8').read()
        assert 'const D=' in html and 'http://' not in html.replace('http://www.w3.org', '') and 'https://' not in html     # fully offline, no CDN
