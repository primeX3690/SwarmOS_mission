"""
Real formation.py / mesh_comms.py (+ optional px4_drone.py) ke saath contract check.
Ye files delta zip mein nahi thi — repo mein ho to ye tests apne-aap chalte hain, warna SKIP.
Run: python tests/run_all.py test_repo_integration
"""
import os, sys, importlib.util, random
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from ursina import Vec3

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')


def _has(name):
    return os.path.exists(os.path.join(ROOT, name + '.py'))


class FD:
    def __init__(self, i, x, z):
        from dag_consensus import ConsensusDAGLedger
        self.id = i; self.position = Vec3(x, 3, z); self.velocity = Vec3(0, 0, 0)
        self.state = 'flying'; self.dag = ConsensusDAGLedger(owner_id=i); self.compromised = False
        self.estimated_position = Vec3(x, 3, z); self.gnss_denied = False


def test_formation_runs_from_belief_via_nav_target():
    if not _has('formation'):
        print("  SKIP (formation.py not in repo)"); return
    import formation, config
    from navigation import nav_target, nav_pos
    offs = formation.get_formation_offsets('grid', 6) if hasattr(formation, 'get_formation_offsets') else None
    assert offs is not None and len(offs) == 6
    d = FD(0, 0.0, 0.0)
    d.estimated_position = Vec3(4.0, 3, 0.0)           # drone sochta hai wo x=4 pe hai (true x=0)
    target = Vec3(4.0, 3, 0.0)                         # slot belief ke hisaab se 'yahin' hai
    formation.move_toward_formation(d, nav_target(d, target), 1 / 60)
    assert abs(d.velocity.x) < 1e-3 and abs(d.velocity.z) < 1e-3   # belief==target => hilna nahi chahiye


def test_mesh_comms_sync_works_with_signed_ledgers():
    if not _has('mesh_comms'):
        print("  SKIP (mesh_comms.py not in repo)"); return
    import mesh_comms
    a, b = FD(0, 0, 0), FD(1, 2, 0)
    a.dag.add_event("A"); b.dag.add_event("B")
    mesh_comms.sync_dags(a, b)
    assert a.dag.size() == b.dag.size() and a.dag.validate_full_dag() and b.dag.validate_full_dag()


def test_mesh_comms_hacker_injection_is_caught():
    if not _has('mesh_comms') or not hasattr(__import__('mesh_comms'), 'hacker_inject_fake_dag_node'):
        print("  SKIP (hacker_inject_fake_dag_node not in repo)"); return
    import mesh_comms
    from dag_consensus import sync_dags_hardened
    a, b = FD(0, 0, 0), FD(1, 2, 0)
    mesh_comms.hacker_inject_fake_dag_node(b)
    assert not b.dag.validate_full_dag()
    sync_dags_hardened(a, b)
    assert a.dag.validate_full_dag() and a.dag.size() == 1


def test_px4_drone_adapter_exposes_fields_navigator_needs():
    if not _has('px4_drone'):
        print("  SKIP (px4_drone.py not in repo)"); return
    src = open(os.path.join(ROOT, 'px4_drone.py'), encoding='utf-8').read()
    for needle in ('position', 'velocity', 'state', 'dag'):
        assert needle in src
    print("  NOTE: px4_drone.py me PX4NavBridge wiring ke liye px4_nav_bridge.py ka docstring dekho")
