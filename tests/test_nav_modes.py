"""nav_modes.py (FULL/DEGRADED/DENIED, GPS spoof guard, seamless switching) + terrain_match.py (map fixes)."""
import math, os, random, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from ursina import Vec3
import config
import navigation
from navigation import update_swarm_navigation
from nav_modes import install, NavModeSupervisor, classify
from terrain_match import TerrainMap, MapMatcher


class D:
    def __init__(self, i, x, z):
        self.id = i; self.position = Vec3(x, 3, z); self.state = 'flying'; self.gnss_denied = False


def _fly(d, v, dt):
    d.position = d.position + v * dt


def test_modes_follow_sensor_availability_and_never_reset_filter():
    random.seed(1)
    navigation.LANDMARKS = []
    d = D(0, 0, 0); install(d)
    sup = NavModeSupervisor(); v = Vec3(2, 0, 1); dt = 0.05
    seen, t = [], 0.0
    for step in range(int(60 / dt)):
        t += dt
        if abs(t - 10) < dt / 2: d.internet_ok = False          # lose internet -> DEGRADED
        if abs(t - 25) < dt / 2: d.gnss_denied = True           # lose GPS -> DENIED
        if abs(t - 45) < dt / 2: d.gnss_denied = False; d.internet_ok = True   # back -> FULL
        _fly(d, v, dt); update_swarm_navigation([d], dt); sup.update([d], t)
        if not seen or seen[-1] != d.nav_mode: seen.append(d.nav_mode)
    assert seen[:4] == ['FULL', 'DEGRADED', 'DENIED', 'FULL'], seen
    assert d.nav_error < 0.3, d.nav_error            # filter continuous: no jump at any switch


def test_rtk_is_more_accurate_than_gps_only():
    def run(rtk):
        random.seed(5); errs = []
        d = D(0, 0, 0); install(d, internet=rtk); d.rtk_ok = rtk
        for _ in range(600):
            _fly(d, Vec3(1, 0, 0), 0.05); update_swarm_navigation([d], 0.05); errs.append(d.nav_error)
        return sum(errs[300:]) / 300
    assert run(True) < 0.7 * run(False)


def _spoof_run(rate, T=60, t_spoof=20, guard=True, seed=3):
    random.seed(seed); navigation.LANDMARKS = []
    d = D(0, 0, 0); install(d)
    if not guard: d.nav.guard = None
    dt = 0.05; t = 0.0; offs = Vec3(0, 0, 0); errs = []
    for _ in range(int(T / dt)):
        t += dt
        if t >= t_spoof:                      # gradual drag-off (rate m/s) — the hard case
            offs = offs + Vec3(rate * dt, 0, 0); d.gnss_spoof = offs
        _fly(d, Vec3(3, 0, 1), dt); update_swarm_navigation([d], dt); errs.append((t, d.nav_error))
    return d, errs


def test_gps_spoof_dragoff_detected_and_damage_bounded():
    d, errs = _spoof_run(0.8)
    g = d.nav.guard
    assert g.first_flag_t is not None, "spoof never detected"
    latency = g.first_flag_t - 20
    peak = max(e for t, e in errs if t > 20)
    final = errs[-1][1]
    assert latency < 4.0, latency
    assert final < 2.0, final
    d2, errs2 = _spoof_run(0.8, guard=False)          # same attack, no guard: filter is dragged away
    assert errs2[-1][1] > 15 * max(final, 0.2), (errs2[-1][1], final)


def test_gps_spoof_jump_rejected():
    random.seed(2); navigation.LANDMARKS = []
    d = D(0, 0, 0); install(d); dt = 0.05
    for i in range(int(30 / dt)):
        if i * dt > 10: d.gnss_spoof = Vec3(60, 0, -40)
        _fly(d, Vec3(2, 0, 0), dt); update_swarm_navigation([d], dt)
    assert d.nav_error < 2.0 and d.nav.guard.suspect


def test_guard_has_no_false_alarms_on_honest_gps():
    flags = 0
    for seed in range(6):
        random.seed(seed); navigation.LANDMARKS = []
        d = D(0, 0, 0); install(d); dt = 0.05
        for _ in range(int(120 / dt)):
            _fly(d, Vec3(3, 0, 2), dt); update_swarm_navigation([d], dt)
        flags += len(d.nav.guard.events)
    assert flags == 0, flags


def test_gps_returns_after_long_denial_is_accepted():
    random.seed(4); navigation.LANDMARKS = []
    d = D(0, 0, 0); install(d); dt = 0.05; d.gnss_denied = False
    for i in range(int(90 / dt)):
        if i * dt == 20: d.gnss_denied = True
        if abs(i * dt - 80) < dt / 2: d.gnss_denied = False
        _fly(d, Vec3(2, 0, 1), dt); update_swarm_navigation([d], dt)
        if abs(i * dt - 79.9) < dt / 2: drift = d.nav_error
    assert drift > 1.0 and d.nav_error < 0.5, (drift, d.nav_error)    # recovered; GNSS wasn't rejected as 'spoof'


def test_terrain_matching_bounds_dead_reckoning_drift():
    def run(use_map, seed):
        random.seed(seed); navigation.LANDMARKS = []
        d = D(0, 0, 0); install(d, grade='imu_only'); d.gnss_denied = True
        tm = TerrainMap(seed=7); mm = MapMatcher(tm)
        dt, errs = 0.25, []
        for i in range(int(900 / dt)):
            _fly(d, Vec3(12, 0, 5), dt); update_swarm_navigation([d], dt)
            if use_map: mm.step(d.position, Vec3(d.nav.x, 0, d.nav.z), d.nav)
            d.estimated_position = Vec3(d.nav.x, d.position.y, d.nav.z)
            errs.append(math.hypot(d.nav.x - d.position.x, d.nav.z - d.position.z))
        return errs, mm
    e0, _ = run(False, 1)
    e1, mm = run(True, 1)
    assert mm.fixes >= 5, mm.fixes
    assert max(e1[len(e1)//3:]) < 40.0, max(e1[len(e1)//3:])         # bounded
    assert e0[-1] > 3 * max(e1[len(e1)//3:]), (e0[-1], max(e1[len(e1)//3:]))
