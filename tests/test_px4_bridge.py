"""PX4 bridge: sirf MEASURED inputs se Navigator chalta hai (truth filter ko kabhi nahi milti)."""
import os, sys, math, random
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from ursina import Vec3
from px4_nav_bridge import PX4NavBridge, bridge_cooperative_ranging, sim_from_ned, ned_from_sim
from navigation import nav_pos


class PD:                                     # px4_drone.py jaisa duck-typed adapter
    def __init__(self, x, z):
        self.position = Vec3(x, 3, z); self.velocity = Vec3(0, 0, 0); self.state = 'flying'


def _fly(seed, T=40.0, dt=0.02, gps_until=None):
    """PX4-style: truth sirf test ke paas; bridge ko noisy measured velocity + GPS fix milta hai."""
    random.seed(seed)
    d = PD(0, 0); b = PX4NavBridge(d)
    bias = (0.03, -0.02)
    v = (1.0, 0.5); t = 0.0
    while t < T:
        d.position = d.position + Vec3(v[0] * dt, 0, v[1] * dt)
        b.on_velocity(v[0] + bias[0] + random.gauss(0, 0.02 / math.sqrt(dt)),
                      v[1] + bias[1] + random.gauss(0, 0.02 / math.sqrt(dt)), dt)
        t += dt
        if gps_until is None or t < gps_until:
            if int(round(t / dt)) % 5 == 0:
                b.on_gps(d.position.x + random.gauss(0, 0.1), d.position.z + random.gauss(0, 0.1), 3)
        else:
            b.on_gps(0, 0, 0)                      # fix lost
    return d, b


def test_gps_keeps_belief_accurate():
    d, b = _fly(1)
    assert math.hypot(b.nav.x - d.position.x, b.nav.z - d.position.z) < 0.3
    assert d.gnss_denied is False and abs(nav_pos(d).x - b.nav.x) < 1e-3


def test_gps_loss_sets_denied_and_drift_grows_slowly_after_calibration():
    d, b = _fly(2, T=40.0, gps_until=20.0)
    err = math.hypot(b.nav.x - d.position.x, b.nav.z - d.position.z)
    assert d.gnss_denied is True and b.nav.mode == 'DEAD-RECKONING'
    assert err < 1.5                                # bias GPS ke saath seekha gaya


def test_ground_drone_does_not_integrate():
    d = PD(0, 0); d.state = 'landed'; b = PX4NavBridge(d)
    for _ in range(100):
        b.on_velocity(0.5, 0.5, 0.02)
    assert b.nav.x == 0 and b.nav.z == 0


def test_cooperative_ranging_via_bridge_improves_denied_follower():
    errs = {}
    for coop in (False, True):
        tot = 0
        for seed in range(6):
            random.seed(seed)
            ds = [PD(0, 0), PD(3, 0), PD(0, 3)]
            bs = [PX4NavBridge(d) for d in ds]
            vs = [(0.8, 0.2), (0.8, 0.2), (0.8, 0.2)]
            t, dt = 0.0, 0.02
            while t < 40:
                for d, v, b in zip(ds, vs, bs):
                    d.position = d.position + Vec3(v[0] * dt, 0, v[1] * dt)
                    b.on_velocity(v[0] + 0.03 + random.gauss(0, 0.02 / math.sqrt(dt)),
                                  v[1] - 0.02 + random.gauss(0, 0.02 / math.sqrt(dt)), dt)
                if int(round(t / dt)) % 5 == 0:
                    bs[0].on_gps(ds[0].position.x + random.gauss(0, .1), ds[0].position.z + random.gauss(0, .1), 3)
                if coop:
                    rf = lambda i, j: math.hypot(ds[i].position.x - ds[j].position.x,
                                                 ds[i].position.z - ds[j].position.z) + random.gauss(0, 0.1)
                    bridge_cooperative_ranging(bs, [(0, 1), (0, 2), (1, 2)], dt, rf)
                t += dt
            tot += sum(math.hypot(b.nav.x - d.position.x, b.nav.z - d.position.z) for d, b in zip(ds[1:], bs[1:]))
        errs[coop] = tot
    assert errs[True] < 0.8 * errs[False], errs


def test_frames_and_mavlink_args():
    v = Vec3(2.0, 5.0, 7.0)                          # east 2, up 5, north 7
    n, e, dwn = ned_from_sim(v)
    assert (n, e, dwn) == (7.0, 2.0, -5.0)
    assert (sim_from_ned(n, e, dwn) - v).length() < 1e-9
    d = PD(2.0, 7.0); d.position = Vec3(2, 5, 7); b = PX4NavBridge(d)
    args = b.vision_position_args(123456)
    assert args[0] == 123456 and args[1:4] == (7.0, 2.0, -5.0) and len(args) == 7
