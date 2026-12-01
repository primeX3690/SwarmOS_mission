"""GNSS-denied navigation: drift real hai, estimate se navigate hota hai, cooperative fix kaam karta hai."""
import math, random, os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from ursina import Vec3
import navigation
from navigation import update_swarm_navigation, nav_pos, nav_target, Navigator
import config


class D:
    def __init__(self, x, z, denied):
        self.position = Vec3(x, 3, z)
        self.state = 'flying'
        self.gnss_denied = denied


def _sim(seed, T=60, dt=1 / 60, anchor=False, coop=False, landmarks=False, denied_from=0.0):
    saved = navigation.LANDMARKS
    navigation.LANDMARKS = config.LANDMARKS if landmarks else []
    random.seed(seed)
    ds = [D(random.uniform(-3, 3), random.uniform(-3, 3), denied_from == 0.0) for _ in range(6)]
    if anchor:
        ds[0].gnss_denied = False
    vs = [Vec3(random.uniform(-1, 1), 0, random.uniform(-1, 1)) for _ in ds]
    t, errs, nees = 0.0, [], []
    while t < T:
        if denied_from and t >= denied_from:
            for d in ds:
                d.gnss_denied = True
        for d, v in zip(ds, vs):
            d.position = d.position + v * dt
        links = [(i, j) for i in range(6) for j in range(i + 1, 6)] if coop else []
        update_swarm_navigation(ds, dt, links)
        t += dt
        if int(round(t / dt)) % 30 == 0:
            errs.append(sum(d.nav_error for d in ds) / len(ds))
            nees += [d.nav.mahalanobis2(d.position.x, d.position.z) for d in ds[1:]]
    navigation.LANDMARKS = saved
    return errs, nees


def _avg(f, seeds=range(8)):
    r = [f(s) for s in seeds]
    return sum(r) / len(r)


def test_denied_error_grows_with_time():
    e10 = _avg(lambda s: _sim(s)[0][19])     # t=10s
    e60 = _avg(lambda s: _sim(s)[0][-1])     # t=60s
    assert e60 > 3 * e10 and e60 > 1.0, (e10, e60)


def test_gnss_keeps_error_small():
    e = _avg(lambda s: _sim(s, anchor=False, denied_from=1e9)[0][-1])
    assert e < 0.2, e


def test_gnss_calibration_reduces_later_drift():
    """30s GNSS ke saath udne ke baad denial => bias calibrated => denied-from-start se kam drift."""
    cold = _avg(lambda s: _sim(s, T=60)[0][-1])
    warm = _avg(lambda s: _sim(s, T=60, denied_from=30.0)[0][-1])
    assert warm < 0.6 * cold, (warm, cold)


def test_cooperative_ranging_beats_ins_only_and_is_consistent():
    ins = _avg(lambda s: _sim(s)[0][-1])
    coop = _avg(lambda s: _sim(s, anchor=True, coop=True)[0][-1])
    assert coop < 0.65 * ins, (coop, ins)
    nees = [x for s in range(8) for x in _sim(s, anchor=True, coop=True)[1]]
    assert sum(nees) / len(nees) < 6.0            # ideal 2 (2 dof)
    assert sum(x < 11.8 for x in nees) / len(nees) > 0.9


def test_landmarks_bound_the_error():
    ins = _avg(lambda s: _sim(s)[0][-1])
    lm = _avg(lambda s: _sim(s, landmarks=True)[0][-1])
    assert lm < ins


def test_navigation_uses_belief_not_truth():
    d = D(0, 0, True)
    d.estimated_position = Vec3(5, 3, 5)             # belief true se alag
    assert nav_pos(d) == Vec3(5, 3, 5)
    tgt = Vec3(10, 3, 10)
    # nav_target: drone ko wahi command milti hai jo belief se milti: true + (target - belief)
    assert (nav_target(d, tgt) - d.position - (tgt - d.estimated_position)).length() < 1e-6


def test_obstacle_avoidance_follows_belief():
    from obstacle import avoid_obstacle
    d = D(20, 20, True)                              # true position obstacle se door
    d.velocity = Vec3(0, 0, 0)
    d.estimated_position = Vec3(1, 3, 0)             # par drone SOCHTA hai obstacle ke paas hai
    avoid_obstacle(d, Vec3(0, 3, 0))
    assert d.velocity.length() > 0                   # belief ke hisaab se push laga
    d2 = D(1, 0, True); d2.velocity = Vec3(0, 0, 0)  # true paas, belief door => push nahi
    d2.estimated_position = Vec3(30, 3, 30)
    avoid_obstacle(d2, Vec3(0, 3, 0))
    assert d2.velocity.length() == 0


def test_ground_drones_do_not_drift():
    random.seed(1)
    d = D(0, 0, True); d.state = 'landed'
    for _ in range(600):
        update_swarm_navigation([d], 1 / 60)
    assert d.nav_error < 0.1
