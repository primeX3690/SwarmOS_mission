"""Defence plugins (Mode A): recon, overwatch formation, non-kinetic track & contain."""
import math, os, sys
from types import SimpleNamespace

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import plugins
from plugins.defence.missions import PerimeterCoordinator
from ops.headless import make_swarm, run
from ops.engine import OpsConfig


def test_recon_sweep_survives_gps_and_link_cut():
    eng, ds = make_swarm(4, seed=31)
    plugins.launch(eng, 'def.recon', profile='FULL', rect=(-60, -40, 60, 40), n_drones=4, swath=15.0)
    run(eng, 20); eng.cut_gps(True); eng.cut_ground_link(True)
    run(eng, 200)
    assert eng.tasks_progress() == (4, 4)


def test_overwatch_formation_reforms_after_loss():
    eng, ds = make_swarm(6, seed=32, cfg=OpsConfig(speed=6.0, comm_range=60.0, formation_spacing=8.0))
    plugins.launch(eng, 'def.overwatch', profile='FULL', path=((0, 30), (120, 30), (120, 120)), speed=6.0, spacing=8.0, shape='circle')
    run(eng, 40)
    eng.kill(2)
    run(eng, 40)
    fl = [d for d in eng.alive() if d.state == 'flying']
    assert len(fl) == 5 and eng.stats['collisions'] == 0
    assert all(not a.my for a in eng.agents.values())                # formation mission: no coverage tasks needed
    assert any('DRONE_LOST|2' in e[2] for e in eng.events)


def test_contain_track_is_nonkinetic_two_shadows_with_standoff():
    eng, ds = make_swarm(8, seed=33)
    plugins.launch(eng, 'def.contain_track', profile='FULL', rect=(-80, -50, 80, 50), n_drones=8, swath=10.0)
    assert eng.responder_slots == 2
    run(eng, 25)
    eng.spawn_threat((10.0, 5.0), vel=(0.5, 0.0))
    run(eng, 8)                                                     # roles settle (drones that were already inside the ring get pushed out)
    mind = 1e9
    for _ in range(300):
        run(eng, 0.1)
        for k, a in eng.agents.items():
            if any(t.startswith('shadow') for t in a.my):
                th = eng.threats['T1']['pos']
                mind = min(mind, math.hypot(a.d.position.x - th[0], a.d.position.z - th[1]))
    assert mind > 0.6 * eng.cfg.standoff, mind                      # never closes inside the standoff ring
    assert 'T1' in eng.metrics['threat_confirm']


def test_high_risk_scout_accepts_string_drone_ids():
    nodes = [
        SimpleNamespace(id='D1', position=(1, 0, 0), battery=80.0),
        SimpleNamespace(id='D2', position=(2, 0, 0), battery=70.0),
    ]
    assert PerimeterCoordinator.lead_scout(nodes).id == 'D2'
