"""Civilian plugins (Mode B): every use-case mission actually runs end-to-end on the Ops Engine."""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import plugins
from ops.headless import make_swarm, run

SMALL = dict(rect=(-60, -40, 60, 40), n_drones=4)


def _run(pid, seconds=200, n=4, **params):
    eng, ds = make_swarm(n, seed=21)
    plugins.launch(eng, pid, profile='FULL', **params)
    run(eng, seconds)
    return eng


def test_agri_sar_mining_area_missions_complete():
    for pid in ('civil.agri', 'civil.sar', 'civil.mining'):
        eng = _run(pid, 260, swath=15.0, **SMALL)
        assert eng.tasks_progress() == (4, 4), (pid, eng.tasks_progress())
        assert eng.stats['collisions'] == 0


def test_railway_powerline_corridor_patrol_completes():
    eng = _run('civil.linear_patrol', 300, polyline=((-80, 0), (0, 30), (80, 0)), n_drones=4, passes=2)
    assert eng.tasks_progress() == (4, 4)


def test_perimeter_patrol_and_single_shadow_intruder_response():
    eng, ds = make_swarm(4, seed=22)
    plugins.launch(eng, 'civil.perimeter', profile='FULL', polyline=((-50, -40), (50, -40), (50, 40), (-50, 40), (-50, -40)), n_drones=4)
    assert eng.responder_slots == 1                                  # civilian: ONE shadow + alert, no surround
    run(eng, 25)
    eng.spawn_threat((0.0, 0.0), tid='INTRUDER')
    run(eng, 35)
    roles = [k for a in eng.agents.values() for k in a.my if k.startswith('shadow')]
    assert len(roles) == 1, roles


def test_anomaly_alert_flow_for_sar_survivor():
    eng, ds = make_swarm(4, seed=23)
    plugins.launch(eng, 'civil.sar', profile='FULL', rect=(-60, -40, 60, 40), n_drones=4, swath=10.0)
    eng.spawn_anomaly((-45.0, -30.0), kind='survivor')
    run(eng, 140)
    assert any('survivor' in a[1] and 'Photo Captured' in a[1] for a in eng.alerts)


def test_every_civilian_plugin_declares_requirements_and_frames():
    found = plugins.discover('CIVILIAN')
    assert {'civil.agri', 'civil.linear_patrol', 'civil.perimeter', 'civil.sar', 'civil.mining'} <= set(found)
    for s in found.values():
        assert s.requires and s.frames and s.anomaly_kinds and s.max_alt_m <= 120.0


def test_new_sector_plugins_run_end_to_end():
    cases = {
        'civil.railway': dict(polyline=((-60, 0), (0, 20), (60, 0)), n_drones=4, passes=2),
        'civil.building_inspection': dict(footprint=((-20, -15), (20, -15), (20, 15), (-20, 15), (-20, -15)), n_drones=4, passes=2),
        'civil.delivery': dict(route=((0, 0), (80, 40)), n_drones=4, passes=1),
        'civil.corporate': dict(rect=(-50, -30, 50, 30), n_drones=4, swath=10.0),
        'civil.government': dict(rect=(-60, -40, 60, 40), n_drones=4, swath=15.0),
    }
    for pid, params in cases.items():
        eng = _run(pid, 320, **params)
        assert eng.tasks_progress() == (4, 4), (pid, eng.tasks_progress())
        assert eng.stats['collisions'] == 0, pid


def test_every_civilian_sector_has_own_ai_slot():
    specs = plugins.discover('CIVILIAN')
    assert {s.sector for s in specs.values()} >= {'agri', 'mining', 'railway', 'utilities', 'building_inspection', 'delivery', 'corporate', 'government', 'rescue', 'security'}
    slots = [s.extra.get('ai_slot') for s in specs.values()]
    assert all(slots) and len(set(slots)) == len(slots), slots
