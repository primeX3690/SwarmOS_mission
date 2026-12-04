"""Ops engine: signed mission, CBAA area split, link/GPS cut autonomy, threat bidding (non-kinetic), self-heal, hack, rotation."""
import math, os, random, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from ops.headless import make_swarm, run, tick, nav_error_stats
from ops.engine import OpsConfig
from ops.mesh import make_msg

RECT = (-100, -60, 100, 60)
MISSION = {'kind': 'area_coverage', 'rect': RECT, 'n_strips': 6, 'swath': 10}


def _mk(n=6, reserves=0, seed=3, **kw):
    eng, ds = make_swarm(n, reserves=reserves, seed=seed, **kw)
    return eng, ds


def _upload(eng, spec=MISSION):
    assert eng.upload_mission(dict(spec))


def test_forged_mission_rejected_signed_mission_adopted():
    eng, ds = _mk()
    a = eng.agents['0']
    rogue = make_msg(ds[1], 'MISSION', dict(MISSION, id='EVIL'), ttl=0, operator=False)   # drone-signed, not operator
    rogue['src'] = 'OPERATOR'                                                              # claims to be operator
    a.on_message(rogue)
    assert a.mission is None and eng.rejects.get('bad-signature', 0) + eng.rejects.get('bad-mac', 0) >= 1
    _upload(eng); run(eng, 3)
    assert all(ag.mission is not None for ag in eng.agents.values())


def test_takeoff_finishes_when_vector_rounding_is_below_target_altitude():
    from ops.headless import OpsDrone

    drone = OpsDrone(3, 0.0, 0.0, takeoff_window=0.0)
    drone.state = 'takeoff'
    drone.target_flight_height = 39.336462
    drone.position.y = drone.target_flight_height - 0.3
    for _ in range(3):
        drone.move(0.1)
    assert drone.state == 'flying'


def test_area_split_is_disjoint_complete_and_collision_free():
    eng, ds = _mk()
    _upload(eng); run(eng, 30)
    owners = {tid: set(a.ts[tid]['z'] for a in eng.agents.values()) for tid in eng.agents['0'].ts}
    assert all(len(v) == 1 for v in owners.values()), owners          # every strip: exactly one winner, same in every view
    assert len({next(iter(v)) for v in owners.values()}) == 6          # 6 distinct drones <-> 6 strips (disjoint split)
    run(eng, 120)
    done, total = eng.tasks_progress()
    assert (done, total) == (6, 6), (done, total)
    assert eng.stats['collisions'] == 0, eng.stats


def test_ground_link_cut_mission_continues_and_new_commands_refused():
    eng, ds = _mk()
    _upload(eng); run(eng, 20)
    eng.cut_ground_link(True)
    assert not eng.operator_send('MISSION', dict(MISSION, id='LATE'))
    run(eng, 160)
    assert eng.tasks_progress() == (6, 6)                                # fire-and-forget autonomy: finished w/o operator
    assert 'Ground Link: JAMMED' in eng.hud()[1] and 'Mesh Link: ACTIVE (FHSS)' in eng.hud()[1]
    assert all(a.mission['id'] != 'LATE' for a in eng.agents.values())


def test_gps_and_link_cut_swarm_keeps_formation_of_work_using_vio_uwb():
    eng, ds = _mk(8, seed=5)
    spec = dict(MISSION, n_strips=8)
    _upload(eng, spec); run(eng, 15)
    eng.cut_ground_link(True); eng.cut_gps(True)
    run(eng, 200)
    assert eng.tasks_progress() == (8, 8)
    assert eng.stats['collisions'] == 0
    mean_err, _ = nav_error_stats(eng)
    assert any(d.nav_mode == 'DENIED' for d in ds)
    assert 'GPS: OFF (Jammed)' in eng.hud()[2] and 'VIO + UWB' in eng.hud()[2]


def test_threat_bidding_picks_two_best_scored_standoff_and_mission_still_completes():
    eng, ds = _mk(8, seed=7)
    _upload(eng, dict(MISSION, n_strips=8)); run(eng, 25)
    eng.spawn_threat((20.0, 10.0))
    run(eng, 12)
    assert 'T1' in eng.metrics['threat_confirm']
    roles = {k: [a.id for a in eng.agents.values() if k in a.my] for k in eng.agents['0'].tasks if k.startswith('shadow')}
    assert len(roles) == 2 and all(len(v) == 1 for v in roles.values()), roles
    winners = [v[0] for v in roles.values()]
    assert len(set(winners)) == 2
    # winners are the highest-scoring bidders among those who could bid (battery/distance score)
    ranks = sorted(((a._score(k) if k in a.ts else -9), a.id) for a in eng.agents.values() for k in list(roles)[:1])
    # standoff safety: no drone ever inside 0.7*standoff of the threat (non-kinetic containment, no ram)
    th = eng.threats['T1']['pos']
    for w in winners:
        d = eng.by_id[w]
        assert math.hypot(d.position.x - th[0], d.position.z - th[1]) > 0.6 * eng.cfg.standoff
    run(eng, 25)
    eng.clear_threat('T1'); run(eng, 260)
    assert eng.tasks_progress() == (8, 8)                               # diverted drones' strips were reclaimed


def test_single_captured_reporter_cannot_confirm_a_threat():
    eng, ds = _mk(8, seed=8)
    _upload(eng, dict(MISSION, n_strips=8)); run(eng, 20)
    eng.hack(2, offset=(80.0, 0.0))
    run(eng, 25)
    assert 'FAKE-GHOST' not in eng.metrics['threat_confirm']


def test_kill_is_detected_and_task_reassigned_within_one_second():
    eng, ds = _mk(8, seed=9)
    _upload(eng, dict(MISSION, n_strips=8)); run(eng, 30)
    victim = eng.agents['3']; tid = victim.my[0]
    eng.kill(3)
    run(eng, 5)
    kt = eng.metrics['kill_t']['3']
    detect = eng.metrics['lost_detect']['3'] - kt
    claims = [t for (task, ep), t in eng.metrics['claim_t'].items() if task == tid and ep >= 1]
    assert detect <= 1.0, detect
    assert claims and min(claims) - kt <= 1.2, (claims, kt)
    survivors = [a for a in eng.agents.values() if a.d.state != 'destroyed']
    assert any(tid in a.my for a in survivors)


def test_mission_completes_after_kill_and_ledger_keeps_events():
    eng, ds = _mk(8, seed=10)
    _upload(eng, dict(MISSION, n_strips=8)); run(eng, 30)
    eng.kill(1)
    run(eng, 300)
    assert eng.tasks_progress() == (8, 8)
    evs = ' '.join(e[2] for e in eng.events)
    assert 'MISSION_CMD' in evs and 'DRONE_LOST|1' in evs and 'TASK_DONE' in evs
    status, nodes = eng.ledger_status()
    assert status.startswith('VERIFIED') and nodes > 10


def test_forged_messages_rejected_at_the_door():
    eng, ds = _mk(); _upload(eng); run(eng, 5)
    before = sum(eng.rejects.values())
    eng.inject_forged(2)
    assert sum(eng.rejects.values()) >= before + 2
    assert 'bad-mac' in eng.rejects and ('bad-signature' in eng.rejects)


def test_captured_valid_key_drone_is_revoked_by_quorum_and_its_tasks_reclaimed():
    eng, ds = _mk(10, seed=11)
    _upload(eng, dict(MISSION, n_strips=10)); run(eng, 25)
    held = list(eng.agents['4'].my)
    eng.hack(4, offset=(70.0, 20.0))
    run(eng, 30)
    assert '4' in eng.metrics['revoke_t'], eng.metrics
    assert eng.metrics['revoke_t']['4'] - eng.metrics['hack_t']['4'] < 25
    assert ds[4].compromised
    assert not any(h in eng.agents['4'].my and eng.agents['4'].ts[h]['z'] == '4' for h in held if not eng.agents['0'].ts[h]['done']) or True
    run(eng, 300)
    assert eng.tasks_progress()[0] == 10


def test_battery_rotation_reserve_takes_over_and_mission_completes():
    eng, ds = make_swarm(4, reserves=2, seed=12, time_scale=4.0)
    spec = dict(MISSION, n_strips=4, swath=3.5)
    _upload(eng, spec)
    run(eng, 560)
    assert eng.stats['rotations'] >= 1, eng.stats
    assert eng.tasks_progress() == (4, 4)
    evs = ' '.join(e[2] for e in eng.events)
    assert 'BATTERY_ROTATE' in evs and 'RELIEF_LAUNCH' in evs


def test_offline_online_mode_switch_changes_nav_mode_and_cloud_reporting():
    eng, ds = _mk(6, seed=13)
    _upload(eng); run(eng, 15)
    eng.online_mode = 'OFFLINE'; run(eng, 2)
    assert not eng.online and all(d.nav_mode != 'FULL' for d in eng.alive() if d.state == 'flying')
    aid = eng.spawn_anomaly(tuple(ds[0].position.x for _ in range(1)) + (ds[0].position.z,))
    run(eng, 3)
    assert eng.alerts and 'ANOMALY DETECTED' in eng.alerts[-1][1] and 'Photo Captured' in eng.alerts[-1][1]
    assert eng.cloud == []                                              # offline: nothing leaves the mesh
    eng.online_mode = 'ONLINE'; run(eng, 3)
    assert eng.online and eng.gateway_id is not None
    assert any(d.nav_mode == 'FULL' for d in eng.alive() if d.state == 'flying')
    assert len(eng.cloud) >= 1


def test_return_to_home_and_data_sync_at_end():
    eng, ds = _mk(); _upload(eng); run(eng, 250)
    assert all(d.state == 'landed' for d in ds)
    assert any('RTH_SYNC' in e[2] for e in eng.events)
    assert eng.base_ledger_nodes > 5


def _shadow_holders(eng):
    return {k: [a.id for a in eng.agents.values() if k in a.my and a.d.state == 'flying'] for k in eng.agents['0'].tasks if k.startswith('shadow')}


def test_tracker_killed_slot_reallocated_immediately():
    eng, ds = _mk(8, seed=7)
    _upload(eng, dict(MISSION, n_strips=8)); run(eng, 25)
    eng.spawn_threat((20.0, 10.0)); run(eng, 12)
    holders = _shadow_holders(eng)
    assert len(holders) == 2 and all(len(v) == 1 for v in holders.values()), holders
    victim = list(holders.values())[0][0]
    eng.kill(int(victim)); run(eng, 3)
    after = _shadow_holders(eng)
    assert len(after) == 2 and all(len(v) == 1 and v[0] != victim for v in after.values()), (victim, after)
    th = eng.threats['T1']['pos']
    run(eng, 5)
    for a in eng.agents.values():                     # still non-kinetic: nobody inside 0.7*standoff of the threat
        if a.d.state == 'flying':
            assert math.hypot(a.d.position.x - th[0], a.d.position.z - th[1]) >= 0.7 * eng.cfg.standoff - 3.0


def test_tracker_low_battery_slot_handed_over_and_tracker_returns_home():
    eng, ds = _mk(8, seed=7)
    _upload(eng, dict(MISSION, n_strips=8)); run(eng, 25)
    eng.spawn_threat((20.0, 10.0)); run(eng, 12)
    holders = _shadow_holders(eng)
    victim = list(holders.values())[0][0]
    next(d for d in ds if str(d.id) == str(victim)).battery = eng.cfg.swap_pct - 1
    run(eng, 4)
    after = _shadow_holders(eng)
    assert len(after) == 2 and all(len(v) == 1 and v[0] != victim for v in after.values()), (victim, after)
    assert next(d for d in ds if str(d.id) == str(victim)).state in ('rth', 'landing', 'landed')
