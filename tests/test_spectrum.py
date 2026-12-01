"""Jammer: real RF model (no coin flip), FHSS, AFH, jammed comms band."""
import os, sys, random
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from ursina import Vec3
import config
from spectrum import SpectrumEnvironment, DRONE_TX_DBM
from jammer import update_signal

JP = Vec3(*config.JAMMER_POSITION)


def _env(mode, active=True, key=None):
    e = SpectrumEnvironment(hop_key=key or config.HOP_KEY)
    e.jammer.mode = mode
    e.jammer_active = active
    return e


def _frac_up(env, a, b, T=40.0, step=0.01):
    n = int(T / step)
    return sum(env.link_up(a, b, i * step) for i in range(n)) / n


def test_link_budget_matches_comms_radius():
    env = _env('barrage', active=False)
    a = Vec3(0, 3, 0)
    assert env.link_up(a, Vec3(config.COMMS_RADIUS, 3, 0), 0.0)
    assert env.reference_signal_percent(a, 0.0) > 95
    assert not env.link_up(a, Vec3(60, 3, 0), 0.0)             # bahut door => link nahi


def test_barrage_kills_comms_inside_zone_not_outside():
    env = _env('barrage')
    inside = Vec3(JP.x + 3, 3, JP.z)
    outside = Vec3(JP.x + 25, 3, JP.z)
    assert _frac_up(env, inside, inside + Vec3(5, 0, 0), T=5) == 0.0
    assert _frac_up(env, outside, outside + Vec3(5, 0, 0), T=5) == 1.0
    assert env.reference_signal_percent(inside, 1.0) == 0.0


def test_no_coin_flip_anymore():
    import jammer, inspect, config as c
    assert not hasattr(c, 'HOP_SUCCESS_CHANCE')
    assert 'random' not in inspect.getsource(jammer)


def test_hop_sequence_is_keyed_and_deterministic():
    a, b, c = _env('spot', False), _env('spot', False), _env('spot', False, key=b'other-key')
    sa = [a.hop_channel(i * config.HOP_DWELL) for i in range(200)]
    sb = [b.hop_channel(i * config.HOP_DWELL) for i in range(200)]
    sc = [c.hop_channel(i * config.HOP_DWELL) for i in range(200)]
    assert sa == sb                      # same key => swarm synchronized
    assert sa != sc                      # alag key => alag sequence (jammer predict nahi kar sakta)
    assert set(sa) == set(config.FREQUENCIES)
    assert 0.1 < sa.count(1) / 200 < 0.3  # ~uniform


def test_spot_jammer_defeated_by_afh_but_hurts_without():
    pos = Vec3(JP.x + 3, 3, JP.z)
    peer = pos + Vec3(4, 0, 0)

    def run(afh):
        config_afh = afh
        import spectrum
        spectrum.AFH_ENABLED = config_afh
        env = _env('spot')
        up, n = 0, 0
        for i in range(4000):                       # 40 s @ 100 Hz
            t = i * 0.01
            env.observe_interference(pos, t)
            if t > 10:                              # AFH ko converge hone do
                up += env.link_up(pos, peer, t); n += 1
        spectrum.AFH_ENABLED = True
        return up / n
    without, with_afh = run(False), run(True)
    assert without < 0.85                            # ~1/5 slots jammed
    # AFH: channel blacklist hota hai (expiry pe dobara test => thoda loss rehta hai, realistic)
    assert with_afh > 0.92 and with_afh > without + 0.1, (without, with_afh)


def test_follower_wins_only_if_reaction_delay_short():
    pos = Vec3(JP.x + 3, 3, JP.z); peer = pos + Vec3(4, 0, 0)
    slow = _env('follower'); slow.jammer.follower_delay = config.HOP_DWELL * 1.5     # hop se pehle retune nahi kar paata
    fast = _env('follower'); fast.jammer.follower_delay = 0.05
    assert _frac_up(slow, pos, peer) > 0.99
    assert _frac_up(fast, pos, peer) < 0.3


def test_sweep_partial_jam():
    pos = Vec3(JP.x + 3, 3, JP.z); peer = pos + Vec3(4, 0, 0)
    f = _frac_up(_env('sweep'), pos, peer)
    assert 0.6 < f < 0.95


class FD:
    def __init__(self, pos):
        self.position = pos; self.state = 'flying'; self.signal_strength = 100
        self.current_frequency = 1; self.rth = False
    def start_rth(self):
        self.state = 'rth'


def test_barrage_zone_triggers_rth_after_hold_time():
    env = _env('barrage'); d = FD(Vec3(JP.x + 2, 3, JP.z)); t = 0.0
    while t < 10 and d.state == 'flying':
        t += 0.02; update_signal(d, 0.02, env, t)
    assert d.state == 'rth' and 2.0 < t < 6.0, t


def test_spot_jam_with_afh_does_not_force_rth():
    env = _env('spot'); d = FD(Vec3(JP.x + 2, 3, JP.z)); t = 0.0
    while t < 30:
        t += 0.02; update_signal(d, 0.02, env, t)
    assert d.state == 'flying'


def test_gnss_jammed_wider_than_comms_zone():
    env = _env('barrage')
    p = Vec3(JP.x + config.JAMMER_RADIUS * 1.4, 3, JP.z)       # comms-denial sphere ke bahar
    assert env.gnss_jammed_at(p)                                  # par GNSS-jam range ke andar
    assert env.link_up(p, p + Vec3(3, 0, 0), 0.0)                 # short mesh link abhi bhi up
    env.jammer_active = False
    assert not env.gnss_jammed_at(p)
