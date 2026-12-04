"""F-key regressions: F2-F8 before F1 must auto-start the mission, F9 only previews, manual keys pause ops, K goes through the engine."""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
try:
    import ursina  # noqa: F401
except ImportError:
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), 'ursina_stub'))
from ops.headless import make_swarm, run


def _overlay(n=8):
    from ops.ursina_bridge import OpsOverlay
    eng, ds = make_swarm(n, seed=5)
    notes, killed = [], []
    ov = OpsOverlay(ds, notes.append, lambda e: None, on_kill=lambda v: killed.append(v.id))
    return ov, ds, notes, killed


def test_f2_before_f1_auto_starts_mission():
    ov, ds, notes, _ = _overlay()
    assert not ov.active
    ov.key('f2')
    assert ov.active and ov.engine is not None and ov._mission is not None
    assert any('Auto-started' in n for n in notes)


def test_f9_only_previews_and_wraps_all_use_cases():
    ov, ds, notes, _ = _overlay()
    seen = set()
    for _ in range(len(ov.use_cases) + 1):
        ov.key('f9')
        seen.add(ov.current_plugin())
    assert not ov.active and seen == set(ov.use_cases)
    assert ov.frame_request is not None            # camera framing requested (screen-corner fix)


def test_manual_keys_pause_ops_and_k_uses_engine():
    ov, ds, notes, killed = _overlay()
    ov.key('f1')
    assert ov.active
    ov.stop()
    assert not ov.active
    ov.key('f1')
    for d in ds:
        d.state = 'flying'
    assert ov.kill_random() and len(killed) == 1


def test_all_f_keys_run_without_error_and_proof_lines():
    ov, ds, notes, _ = _overlay(10)
    for k in ('f9', 'f1', 'f2', 'f2', 'f3', 'f6', 'f7', 'f7', 'f7', 'f8', 'f4', 'f4', 'f5'):
        assert ov.key(k) is True
    assert all('<' not in n for n in notes), "'<' breaks Ursina Text markup"
    assert ov.proof_lines()


def test_new_keys_drive_existing_mesh_gps_link_and_rth_controls():
    ov, ds, notes, _ = _overlay()
    ov.key('f1')

    assert ov.key('i') and ov.engine.online_mode == 'OFFLINE'
    assert ov.key('q') and ov.engine.cut_gps_all
    assert ov.key('v') and not ov.engine.ground_link_up
    assert ov.key('v') and ov.engine.ground_link_up

    for d in ds:
        d.state = 'flying'
    assert ov.key('r')
    assert sum(d.state == 'rth' for d in ds) == 1
    assert ov._rth_queue
    ov.pre(1.0)
    assert sum(d.state == 'rth' for d in ds) >= 2
    assert any('Staggered RTH queued' in n for n in notes)


def test_new_keys_cycle_vehicle_profile_join_reserve_and_rotate_battery():
    ov, ds, notes, _ = _overlay()
    ov.key('f1')
    assert ov.key('d') and ov._vehicle_profiles[ov._vehicle_profile_index] == 'FIXED_WING'

    for d in ds:
        d.state = 'flying'
    reserve = ds[-1]
    reserve.state = 'landed'
    reserve.battery = 100.0
    assert ov.key('s') and reserve.state == 'takeoff'

    victim = ds[0]
    victim.state = 'flying'
    ov.engine.agents[str(victim.id)].my = ['assigned-task']
    assert ov.key('b') and victim.battery <= ov.engine.cfg.swap_pct
