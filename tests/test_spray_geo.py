"""Spraying (rate control, tank budget, polygon geofence, drift) + geo frame (exact GPS in alerts)."""
import math, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, '..'))
import geo
from ops import spray as SP, tasks as T
from ops.headless import make_swarm, run
from ops.engine import OpsConfig

FIELD = [(-60, -40), (40, -40), (40, 0), (0, 0), (0, 40), (-60, 40)]       # concave L-shape


def test_flow_follows_ground_speed_so_dose_stays_on_target():
    for v in (3.0, 6.0, 9.0):
        assert abs(SP.flow_lpm(20.0, 8.0, v) / 60.0 / (8.0 * v) * 1e4 - 20.0) < 1e-9        # L/ha recovered at every speed


def test_drift_and_polygon_helpers():
    assert SP.drift_offset((2.0, 0.0), 3.0, 3.0) == (2.0, 0.0)
    assert SP.point_in_polygon((-30, -20), FIELD) and not SP.point_in_polygon((20, 20), FIELD)    # (20,20) is the notch
    assert abs(SP.polygon_area_m2(FIELD) - 6400.0) < 1e-6


def test_polygon_rows_are_clipped_to_the_field_and_flag_working_legs():
    tasks = T.split_polygon(FIELD, 10 ** 6, 8.0, overlap=0.1)
    for tk in tasks:
        for k in range(1, len(tk.waypoints)):
            if tk.meta['leg_on'][k]:
                (x, za), (_, zb) = tk.waypoints[k - 1], tk.waypoints[k]
                assert SP.point_in_polygon((x, (za + zb) / 2), FIELD)                       # working leg mid-point is inside the field
    assert len(tasks) > 8


def test_valve_stays_shut_when_drifted_landing_is_outside_and_sections_clip_at_the_border():
    sp = SP.Sprayer(tank_l=5, rate_l_ha=20, swath=8, pitch=7.2)
    assert not sp.update((100, 100), (8, 0), (0, 0), True, FIELD, 0.1)                      # far outside
    assert not sp.update((-10, -20), (8, 0), (0, 0), False, FIELD, 0.1)                     # transit leg
    assert sp.update((-30, -20), (8, 0), (0, 0), True, FIELD, 0.1) and sp.section_frac == 1.0
    sp.update((-30, 38), (8, 0), (0, 0), True, FIELD, 0.1)                                  # 2 m from the north border: part of the boom is off
    assert 0.0 < sp.section_frac < 1.0


def test_plan_reports_tank_loads_and_row_feasibility():
    p = SP.plan(FIELD, 3.0, 20.0, 8.0, 8.0)
    assert p['area_ha'] == 0.64 and p['litres_total'] == 12.8 and p['tank_ok_for_longest_row']
    assert not SP.plan(FIELD, 0.5, 20.0, 8.0, 8.0)['tank_ok_for_longest_row']


def test_spray_mission_covers_the_field_without_oversprays_and_budgets_tanks():
    eng, ds = make_swarm(6, reserves=3, seed=3, time_scale=2.0)
    eng.upload_mission(SP.make_spray_mission(FIELD, 6, tank_l=3.0, rate_l_ha=20.0))
    run(eng, 400)
    rep = eng.spray_cov.report(20.0)
    assert eng.tasks_progress()[0] == eng.tasks_progress()[1]
    assert rep['covered_pct'] >= 85.0 and rep['oversprayed_outside_m2'] == 0.0
    assert 0.8 * 20.0 <= rep['mean_dose_l_ha'] <= 1.1 * 20.0
    assert not any(e[2].startswith('TANK_EMPTY') for e in eng.events)                       # never started a row it could not finish


def test_geo_roundtrip_and_alert_carries_gps():
    f = geo.LocalFrame(26.7606, 83.3732)                                                    # Gorakhpur
    lat, lon = f.to_latlon(500.0, -300.0)
    x, z = f.to_local(lat, lon)
    assert abs(x - 500.0) < 1e-6 and abs(z + 300.0) < 1e-6
    assert abs(geo.haversine_m(f.lat0, f.lon0, lat, lon) - math.hypot(500, 300)) < 2.0       # < 2 m over 583 m
    cfg = OpsConfig(speed=8.0, home_latlon=(26.7606, 83.3732))
    eng, ds = make_swarm(4, seed=2, cfg=cfg)
    eng.spawn_anomaly((10.0, 10.0), kind='probe')
    eng.upload_mission({'kind': 'area_coverage', 'rect': (-30, -30, 30, 30), 'n_strips': 4, 'swath': 10.0})
    run(eng, 200)
    assert any('GPS: 26.' in a[1] and ',83.' in a[1] for a in eng.alerts)
    rep = [r for d in ds for r in d.mission_data.get('reports', [])]
    assert rep and 'gps' in rep[0]
