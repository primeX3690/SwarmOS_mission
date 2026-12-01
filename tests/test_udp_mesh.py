"""hw/udp_mesh.py over real UDP sockets on loopback (unicast peers stand in for broadcast)."""
import os, sys, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from types import SimpleNamespace
import crypto_identity
from dag_consensus import ConsensusDAGLedger
from hw.udp_mesh import UdpMesh, MAGIC


def _node(i, auth):
    d = SimpleNamespace(id=str(i), dag=ConsensusDAGLedger(owner_id=str(i)))
    return d, UdpMesh(d, auth.enroll(str(i)), auth, port=0, bcast=(), peers=[]).start()


def _wait(cond, timeout=3.0):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if cond():
            return True
        time.sleep(0.02)
    return False


def _link(ms):
    for a in ms:
        for b in ms:
            if a is not b:
                a.add_peer(('127.0.0.1', b.port))


def test_dag_nodes_and_last_gasp_cross_the_udp_mesh_without_internet():
    crypto_identity.reset_default_authority(); auth = crypto_identity.get_default_authority()
    (a, ma), (b, mb), (c, mc) = _node('A', auth), _node('B', auth), _node('C', auth)
    got = []
    mc.on_last_gasp = lambda src, info: got.append((src, info))
    try:
        _link([ma, mb, mc])
        for m in (ma, mb, mc):
            m.send_hello()
        assert _wait(lambda: mb.trust.public_key('A') and mc.trust.public_key('A'))
        for k in range(4):
            a.dag.add_event(f"WP_{k}")
        ma.broadcast_dag()
        assert _wait(lambda: b.dag.size() == a.dag.size() and c.dag.size() == a.dag.size()), (a.dag.size(), b.dag.size(), c.dag.size())
        assert b.dag.validate_full_dag()
        a.dag.add_event("CRITICAL_BATTERY")
        ma.last_gasp('BATTERY_CRITICAL', (12.0, -7.5), 3.0)
        assert _wait(lambda: got), mc.stats
        assert got[0][0] == 'A' and got[0][1]['reason'] == 'BATTERY_CRITICAL' and got[0][1]['pos'] == [12.0, -7.5]
        assert _wait(lambda: any('CRITICAL_BATTERY' in n.event for n in c.dag.nodes.values()))       # newest ledger node survived the loss
    finally:
        for m in (ma, mb, mc):
            m.stop()


def test_forged_replayed_and_unknown_packets_are_dropped():
    crypto_identity.reset_default_authority(); auth = crypto_identity.get_default_authority()
    (a, ma), (b, mb) = _node('A', auth), _node('B', auth)
    try:
        _link([ma, mb]); ma.send_hello(); assert _wait(lambda: mb.trust.public_key('A'))
        a.dag.add_event("X"); ma.broadcast_dag(); assert _wait(lambda: b.dag.size() == a.dag.size())
        pkt = ma._wire('DAGNODE', {'node': {'i': 99, 'e': 'FORGED', 'p': [], 't': time.time(), 'a': 'A', 's': None}})
        bad = bytearray(pkt); bad[-5] ^= 0x01                                   # bit-flip -> signature invalid
        before = mb.stats['bad_sig']
        mb.handle(bytes(bad)); assert mb.stats['bad_sig'] == before + 1
        mb.handle(pkt); mb.handle(pkt)                                           # same seq twice -> replay
        assert mb.stats['replay'] >= 1
        size = b.dag.size()
        assert not any(n.event == 'FORGED' for n in b.dag.nodes.values()) and b.dag.size() == size
        rogue = crypto_identity.DroneIdentity('EVIL')                            # key never certified by the authority
        m2 = UdpMesh(SimpleNamespace(id='EVIL', dag=a.dag), rogue, SimpleNamespace(trust=auth.trust, certificate=lambda i: b'\x00' * 64), port=0, bcast=(), peers=[])
        raw_pkt = m2._wire('HELLO', {'pk': rogue.public_key.hex(), 'cert': (b'\x00' * 64).hex()})
        mb.handle(raw_pkt); assert mb.trust.public_key('EVIL') is None
        assert MAGIC == b'SWM1'
    finally:
        ma.stop(); mb.stop()
