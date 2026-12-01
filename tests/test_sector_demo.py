"""F8 sector-aware anomalies + headless demo profile/sector selection (sector-agnostic: har available plugin par chalta hai)."""
import os, random, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, '..'))
import plugins, profiles
from ops import sector_demo
from ops import tasks as T
from ops.headless import make_swarm, demo, run
from ops.ursina_bridge import OpsOverlay


class _D:      # minimal drone stand-in for OpsOverlay key handling
    pass


def test_pick_kind_round_robins_plugin_kinds_and_defaults_to_intruder():
    for spec in plugins.discover(profiles.build_mode()).values():
        kinds = spec.anomaly_kinds
        assert [sector_demo.pick_kind(spec, i) for i in range(len(kinds) * 2)] == list(kinds) * 2
    assert sector_demo.pick_kind(None, 0) == 'intruder'


def test_anomaly_spot_lies_on_mission_geometry():
    rng = random.Random(1)
    line = {'polyline': [[0, 0], [100, 0]]}
    for _ in range(50):
        x, z = sector_demo.anomaly_spot(line, rng=rng)
        assert -3 <= x <= 103 and abs(z) < 3                      # centre-line (+ small jitter)
    area = {'rect': [-100, -60, 100, 60]}
    for _ in range(50):
        x, z = sector_demo.anomaly_spot(area, rng=rng)
        assert -100 <= x <= 100 and -60 <= z <= 60
    x, z = sector_demo.anomaly_spot(None, extent=14.0, rng=rng)
    assert abs(x) <= 14 and abs(z) <= 14


def test_f8_plants_the_selected_sectors_own_kinds_in_order():
    eng_ds, markers, notes = make_swarm(4, seed=2, profile=profiles.build_mode()), [], []
    eng, ds = eng_ds
    ov = OpsOverlay(ds, notes.append, lambda *_: None, spawn_marker=lambda p, kind='': markers.append(kind))
    ov.engine = eng
    ov.use_cases = sorted(plugins.discover(profiles.build_mode()))
    for pid in ov.use_cases:
        spec = plugins.get(pid, ov.profile)
        ov.uc_index = ov.use_cases.index(pid); ov._mission = None; ov._anom_i = 0
        eng.world_anomalies.clear(); markers.clear()
        for _ in spec.anomaly_kinds:
            assert ov.key('f8')
        assert [a['kind'] for a in eng.world_anomalies] == list(spec.anomaly_kinds)
        assert markers == list(spec.anomaly_kinds)


def test_headless_demo_honours_profile_and_sector():
    sector = sorted({s.sector for s in plugins.discover(profiles.build_mode()).values()})[0]
    eng = demo(seed=3, profile=profiles.build_mode(), sector=sector, seconds=60)
    assert eng.profile == profiles.build_mode()
    spec = [s for s in plugins.discover(profiles.build_mode()).values() if s.sector == sector][0]
    assert {a['kind'] for a in eng.world_anomalies} == set(spec.anomaly_kinds)


# ------------------------------------------------------------------ coverage engineering (survey side-lap, footprint, line tracking)
def test_survey_rows_side_lap_gives_no_gap_and_buffers_the_border():
    for swath in (4.0, 8.0, 15.0, 18.0):
        for ov in (0.2, 0.3):
            xs = T.survey_rows(-100.0, 100.0, swath, ov)
            pitch, e = swath * (1 - ov), ov * swath / 2
            assert all(b - a <= pitch + 1e-9 for a, b in zip(xs, xs[1:]))                 # adjacent footprints overlap
            assert xs[0] - swath / 2 <= -100.0 - e + 1e-9 and xs[-1] + swath / 2 >= 100.0 + e - 1e-9   # border buffer


def test_split_area_has_no_seam_between_drone_strips_and_legacy_is_unchanged_at_zero_overlap():
    rect = (-100, -60, 100, 60)
    xs = sorted({round(w[0], 6) for t in T.split_area(rect, 8, 15.0, overlap=0.3) for w in t.waypoints})
    assert max(b - a for a, b in zip(xs, xs[1:])) <= 15.0 * 0.7 + 1e-6                   # incl. the seam between strips
    legacy = T.split_area(rect, 8, 15.0)
    assert len(legacy) == 8 and legacy[0].waypoints == T.lawnmower(-100, -60, -75, 60, 15.0)


def test_survey_sensor_reach_follows_swath_not_a_fixed_radius():
    eng, ds = make_swarm(2, seed=1, profile=profiles.build_mode())
    ag = next(iter(eng.agents.values()))
    ag.mission = {'kind': 'area_coverage', 'swath': 30.0}
    assert ag._detect_radius() == 15.0
    ag.mission = {'kind': 'area_coverage', 'swath': 2.0}
    assert ag._detect_radius() == eng.cfg.detect_range
    ag.mission = {'kind': 'something_else'}
    assert ag._detect_radius() == eng.cfg.detect_range


def test_track_line_pulls_a_wind_pushed_drone_back_onto_the_leg():
    eng, ds = make_swarm(2, seed=1, profile=profiles.build_mode())
    ag = next(iter(eng.agents.values()))
    me = type('P', (), {'x': 5.0, 'z': 30.0})
    leg = T.Task('t', 'strip', [(0.0, 0.0), (0.0, 100.0)])
    tx, tz = ag._track_line(leg, 1, me)
    assert tx == 0.0 and tz > 30.0                                                       # carrot is on the line, ahead of the drone
    assert ag._track_line(leg, 1, type('Q', (), {'x': 500.0, 'z': 30.0})) == (0.0, 100.0)   # far off the line -> plain pursuit
    assert ag._track_line(T.Task('s', 'shadow', [(0, 0), (0, 100)]), 1, me) == (0, 100)      # non-coverage tasks untouched


def test_area_sweep_detects_every_anomaly_planted_inside_the_rect():
    area = [(pid, s) for pid, s in sorted(plugins.discover(profiles.build_mode()).items())
            if s.mission(n_drones=8)['kind'] == 'area_coverage']
    if not area:
        return                                                                           # corridor-only build: nothing to sweep
    pid, spec = area[0]
    m = spec.mission(n_drones=8)
    x0, z0, x1, z1 = m['rect']
    eng, ds = make_swarm(8, reserves=1, seed=1, time_scale=2.0, profile=profiles.build_mode())
    if spec.configure:
        spec.configure(eng)
    rng = random.Random(7)
    for _ in range(16):
        eng.spawn_anomaly((rng.uniform(x0, x1), rng.uniform(z0, z1)), kind='probe')
    eng.upload_mission(dict(m))
    run(eng, 700)
    missed = [a['id'] for a in eng.world_anomalies if not any(f"ANOMALY|{a['id']}|" in e[2] for e in eng.events)]
    assert not missed, missed
