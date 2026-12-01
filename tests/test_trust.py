"""trust.py — captured drone: reputation, quorum vote, key revocation, corroboration."""
import os, random, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import crypto_identity
from dag_consensus import ConsensusDAGLedger, sync_dags_hardened
from trust import TrustManager, RevocationVote, RevocationCert, Corroboration, gossip, bft_params


class N:
    """node = drone-ish: id, dag, trust, true pos"""
    def __init__(self, i, x, z):
        self.id = str(i); self.dag = ConsensusDAGLedger(owner_id=self.id); self.compromised = False
        self.trust = TrustManager(self.id, self.dag); self.x, self.z = x, z


def _swarm(n=12, seed=1):
    crypto_identity.reset_default_authority()
    random.seed(seed)
    return [N(i, random.uniform(0, 30), random.uniform(0, 30)) for i in range(n)]


def _captured_attack(swarm, attacker, rounds=12):
    """attacker (valid key!) har round false position claim bhejta hai (40 m off). Har honest peer apni UWB range se check."""
    for r in range(rounds):
        for o in swarm:
            if o is attacker: continue
            true_range = ((o.x - attacker.x) ** 2 + (o.z - attacker.z) ** 2) ** 0.5 + random.gauss(0, 0.1)
            claimed = (attacker.x + 40, attacker.z)
            o.trust.observe_position_claim(attacker.id, claimed, (o.x, o.z), true_range, tol=1.0, now=r)
            v = o.trust.maybe_vote(attacker.id, now=r)
        # mesh gossip rounds
        for _ in range(2):
            for a in swarm:
                for b in swarm:
                    if a is not b: gossip(a.trust, b.trust)


def test_bft_quorum_math():
    assert bft_params(15) == (4, 9) and bft_params(4) == (1, 3) and bft_params(3)[1] <= 2


def test_captured_drone_is_revoked_by_quorum_and_blocked():
    sw = _swarm(); bad = sw[3]
    bad.dag.add_event("VALID_BEFORE_CAPTURE")                 # honest history of the drone, before capture
    for d in sw: sync_dags_hardened(d, bad)
    _captured_attack(sw, bad)
    honest = [d for d in sw if d is not bad]
    assert all(bad.id in d.dag.revoked for d in honest), [bad.id in d.dag.revoked for d in honest]
    # new signed (valid key) lie after revocation, relayed by an honest peer that hasn't heard of the revocation
    from dag_ledger import DAGNode
    relay = N("relay", 1, 1)
    sync_dags_hardened(relay, honest[0])                          # relay shares genesis + history
    fresh = DAGNode(relay.dag.size() + 5, "FAKE_LATE_EVENT", sorted(relay.dag.tips)[:1], author=bad.id)
    fresh.sign_with(bad.dag.identity)                             # VALID signature: captured key
    relay.dag.nodes[fresh.id] = fresh
    rep_before = honest[0].dag.reputation.get("relay", 0)
    res = honest[0].dag.merge(relay.dag, source_id="relay")
    assert res['rejected'] >= 1 and honest[0].dag.reject_reasons.get('revoked-key', 0) >= 1, (res, honest[0].dag.reject_reasons)
    assert honest[0].dag.reputation.get("relay", 0) >= rep_before        # honest relay not punished
    assert honest[0].dag.merge(bad.dag, source_id=bad.id)['accepted'] == 0   # direct link from captured drone: closed
    assert all(d.dag.validate_full_dag() for d in honest)       # old valid history intact, ledgers still valid
    assert any("VALID_BEFORE_CAPTURE" == n.event for n in honest[0].dag.nodes.values())


def test_honest_drones_never_revoked_by_noisy_ranging():
    sw = _swarm(12, seed=4)
    for r in range(80):
        for o in sw:
            for p in sw:
                if o is p: continue
                tr = ((o.x - p.x) ** 2 + (o.z - p.z) ** 2) ** 0.5 + random.gauss(0, 0.15)
                o.trust.observe_position_claim(p.id, (p.x + random.gauss(0, 0.2), p.z + random.gauss(0, 0.2)),
                                               (o.x, o.z), tr, tol=1.5, now=r)
                o.trust.maybe_vote(p.id, now=r)
    assert all(not d.dag.revoked for d in sw)


def test_colluders_below_quorum_cannot_revoke_honest_drone():
    sw = _swarm(12, seed=2); victim = sw[0]
    f, q = bft_params(len(sw))
    colluders = sw[1:1 + f]                                     # f captured drones
    for c in colluders:
        c.trust.score[victim.id] = 99.0; c.trust.since[victim.id] = 0.0
        c.trust.maybe_vote(victim.id, now=1)
    for _ in range(3):
        for a in sw:
            for b in sw:
                if a is not b: gossip(a.trust, b.trust)
    assert all(victim.id not in d.dag.revoked for d in sw if d is not victim)


def test_forged_and_malformed_certs_rejected():
    sw = _swarm(10, seed=3); victim = sw[0]; obs = sw[5]
    v_self = RevocationVote.create(victim.trust.identity, victim.id, 0.0)          # target votes against itself
    dup = [RevocationVote.create(sw[1].trust.identity, victim.id, 0.0)] * 9        # one voter, 9 copies
    assert not obs.trust.receive_cert(RevocationCert(victim.id, [v_self] + dup))
    bad_sig = RevocationVote(victim.id, sw[2].id, 0.0, b"\x00" * 64)               # forged signature
    assert not obs.trust.receive_cert(RevocationCert(victim.id, [bad_sig] * 9))
    # unknown voter (not enrolled): invalid
    fake = RevocationVote(victim.id, "ghost", 0.0, b"\x01" * 64)
    assert not obs.trust.receive_cert(RevocationCert(victim.id, [fake] * 9))
    assert victim.id not in obs.dag.revoked


def test_threat_claim_needs_k_independent_signers():
    c = Corroboration(k=bft_params(12)[0] + 1)
    assert not c.add("captured", "THREAT@(10,10)")
    assert not c.add("captured", "THREAT@(10,10)")           # same signer twice = still 1
    assert not c.add("d1", "THREAT@(10,10)", revoked={"d1"})  # revoked signer ignored
    for s in ["d2", "d3", "d4"]: c.add(s, "THREAT@(10,10)")
    assert c.confirmed("THREAT@(10,10)")
