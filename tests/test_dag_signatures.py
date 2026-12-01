"""DAG: per-drone Ed25519 signatures — sahi-hash wala fake event ab accept nahi hota."""
import os, sys, random
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import crypto_identity as ci
import ed25519_ref
from dag_ledger import DAGLedger, DAGNode, GENESIS_ID
from dag_consensus import ConsensusDAGLedger, sync_dags_hardened, inject_forged_event


class FD:
    def __init__(self, i, dag):
        self.id, self.dag, self.compromised = i, dag, False


def _swarm(n=5):
    ci.reset_default_authority()
    return [FD(i, ConsensusDAGLedger(owner_id=i)) for i in range(n)]


def test_ed25519_fallback_matches_rfc8032_and_cryptography():
    sec = bytes.fromhex("9d61b19deffd5a60ba844af492ec2cc44449c5697b326919703bac031cae7f60")
    assert ed25519_ref.public_key(sec).hex() == "d75a980182b10ab7d54bfed3c964073a0ee172f3daa62325af021a68f707511a"
    assert ed25519_ref.sign(sec, b"").hex() == ("e5564300c360ac729086e2cc806e828a84877f1eb8e5d974d873e065224901555f"
                                              "b8821590a33bacc61e39701cf9b46bd25bf5f0595bbe24655141438e7a100b")
    ident = ci.DroneIdentity("x", secret=sec)
    assert ident.public_key == ed25519_ref.public_key(sec)
    assert ed25519_ref.verify(ident.public_key, b"m", ident.sign(b"m"))
    assert not ed25519_ref.verify(ident.public_key, b"m2", ident.sign(b"m"))


def test_baseline_hash_check_cannot_catch_forged_event():
    a, b = FD('A', DAGLedger()), FD('B', DAGLedger())
    inject_forged_event(b)
    a.dag.merge(b.dag)
    assert a.dag.size() == 2 and a.dag.validate_full_dag()          # GAP: accepted + 'valid'


def test_hardened_rejects_forged_event_with_valid_hash():
    s = _swarm(2)
    s[0].dag.add_event("LAUNCH"); s[1].dag.add_event("LAUNCH_B")
    inject_forged_event(s[1])
    before = s[0].dag.size()
    r = s[0].dag.merge(s[1].dag, source_id=1)
    assert r['rejected'] == 1 and s[0].dag.reject_reasons.get('bad-signature') == 1
    assert s[0].dag.size() == before + 1                            # sirf honest LAUNCH_B aaya
    assert s[0].dag.validate_full_dag()


def test_unsigned_and_unknown_author_and_impersonation_rejected():
    s = _swarm(3)
    led = s[0].dag
    # unsigned
    n1 = DAGNode(1, "X", sorted(led.tips)[:1], author=1)
    # unknown author (attacker ki khud ki key, authority ne enroll nahi ki)
    rogue = ci.DroneIdentity("rogue")
    n2 = DAGNode(1, "Y", sorted(led.tips)[:1], author="rogue").sign_with(rogue)
    # impersonation: enrolled attacker (drone 2) drone 1 ke naam se sign kare
    n3 = DAGNode(1, "Z", sorted(led.tips)[:1], author="1")
    n3.signature = led.authority.enroll(2).sign(bytes.fromhex(n3.hash))
    for n, why in ((n1, 'unsigned'), (n2, 'unknown-author'), (n3, 'bad-signature')):
        ok, reason = led.check_node(n.id, n)
        assert not ok and reason == why, (reason, why)


def test_tamper_after_signing_rejected():
    s = _swarm(2)
    node = s[1].dag.add_event("MOVE_TO_A")
    node.event = "MOVE_TO_ENEMY"                                      # hash/sig ab stale
    assert s[0].dag.merge(s[1].dag, source_id=1)['rejected'] == 1


def test_honest_mesh_converges_with_shared_genesis():
    s = _swarm(6)
    for step in range(3):
        for d in s:
            d.dag.add_event(f"E{step}_{d.id}")
    for _ in range(4):
        for i in range(6):
            for j in range(i + 1, 6):
                sync_dags_hardened(s[i], s[j])
    sizes = {d.dag.size() for d in s}
    assert sizes == {1 + 6 * 3}, sizes                                # 1 shared genesis + 18 events
    assert all(d.dag.validate_full_dag() for d in s)
    assert not any(d.compromised for d in s)


def test_repeated_forgery_quarantines_attacker():
    s = _swarm(3)
    for _ in range(4):
        inject_forged_event(s[0], event=f"EVIL{random.random()}")
        sync_dags_hardened(s[1], s[0])
    assert 0 in s[1].dag.quarantined and s[0].compromised


def test_out_of_order_nodes_attach_and_orphans_held_back():
    s = _swarm(2)
    a = s[0].dag
    for i in range(4):
        a.add_event(f"E{i}")
    # parents ko dict se reorder kar do: children pehle
    ordered = dict(reversed(list(a.nodes.items())))
    class Fake: pass
    f = Fake(); f.nodes = ordered
    r = s[1].dag.merge(f)
    assert r['accepted'] == 4 and r['orphaned'] == 0
    # orphan: parent missing
    s2 = _swarm(2)
    n = s2[0].dag.add_event("E0"); n2 = s2[0].dag.add_event("E1")
    g = Fake(); g.nodes = {n2.id: n2}
    r = s2[1].dag.merge(g)
    assert r['accepted'] == 0 and r['orphaned'] == 1


def test_node_id_is_content_bound():
    s = _swarm(1)
    n = s[0].dag.add_event("A")
    assert n.id.startswith(f"{n.index}_{n.hash[:16]}")
    assert GENESIS_ID in s[0].dag.nodes
