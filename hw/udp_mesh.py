"""
hw/udp_mesh.py — internet-free UDP mesh: DAG node gossip + LAST-GASP broadcast
==============================================================================
Runs on local Wi-Fi (ad-hoc / mesh AP) or a radio modem that presents an IP interface (e.g. Doodle Labs / RFD900 via PPP / SiK-over-IP).
No internet, no server. Broadcast (255.255.255.255 or the subnet broadcast) and/or unicast `peers`.

Packet  =  b'SWM1' | ed25519 signature (64 B) | canonical JSON  (<= 1400 B, one DAG node per packet)
   HELLO     : {pk, cert}    authority-signed certificate -> receivers learn the sender's key with NO network (TrustStore)
   DAGNODE   : {node}        one signed DAGNode; receiver feeds it to ConsensusDAGLedger.merge(source_id=...) so signature, parent-closure,
                             revocation and quarantine are enforced exactly as on the simulated mesh
   LASTGASP  : {pos, reason, battery, tips, nodes[<=3]}   sent as a burst (x3) when the drone is about to be lost (battery critical,
                             crash/free-fall detected, link-loss + failsafe landing); carries position + latest ledger nodes so mission history survives
Defences: signature on EVERY packet, timestamp skew window, per-source sequence (replay), per-source rate limit (flood), packet size cap.
Honest limits: no encryption (add DTLS / ChaCha20-Poly1305 with a pre-shared mission key for confidentiality), UDP is lossy (gossip re-sends
unacked tips every `gossip_period`; LASTGASP is repeated), broadcast range = your radio's range.
"""
import json
import socket
import threading
import time

from crypto_identity import TrustStore, verify_signature
from dag_ledger import DAGNode

MAGIC = b'SWM1'
MAX_PKT = 1400
SKEW_S = 30.0
RATE_PER_S = 60


def node_to_dict(n):
    return {'i': n.index, 'e': n.event, 'p': list(n.parent_ids), 't': n.timestamp, 'a': n.author,
            's': (n.signature.hex() if n.signature else None)}


def node_from_dict(d):
    return DAGNode(d['i'], d['e'], d['p'], timestamp=d['t'], author=d['a'], signature=bytes.fromhex(d['s']) if d['s'] else None)


class _Bag:
    def __init__(self, nodes):
        self.nodes = nodes


class UdpMesh:
    def __init__(self, drone, identity, authority, port=14650, bcast=('255.255.255.255',), peers=(), clock=time.time,
                 gossip_period=1.0, on_last_gasp=None, on_event=None):
        self.d, self.identity, self.authority = drone, identity, authority
        self.id = str(identity.drone_id)
        self.trust = TrustStore(authority.trust.authority_public_key)   # own copy: only authority-certified keys are believed
        self.port, self.bcast, self.peers = port, list(bcast), list(peers)
        self.clock, self.gossip_period = clock, gossip_period
        self.on_last_gasp, self.on_event = on_last_gasp, on_event
        self.seq, self.rx_seq, self.rate = 0, {}, {}
        self.orphans = {}                                      # nodes whose parents have not arrived yet (UDP reordering / loss)
        self.sent_ids, self.last_gasps, self.stats = set(), {}, {'rx': 0, 'bad_sig': 0, 'replay': 0, 'skew': 0, 'rate': 0, 'oversize': 0,
                                                              'merged': 0, 'rejected': 0, 'tx': 0, 'unknown_key': 0}
        self._t_gossip = 0.0
        self.sock, self._thr, self._run = None, None, False
        self._cert = authority.certificate(self.id)

    # ---------------------------------------------------------------- lifecycle
    def start(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        s.bind(('', self.port))
        s.settimeout(0.05)
        self.sock, self.port, self._run = s, s.getsockname()[1], True
        self._thr = threading.Thread(target=self._loop, daemon=True)
        self._thr.start()
        return self

    def stop(self):
        self._run = False
        if self._thr:
            self._thr.join(timeout=1.0)
        if self.sock:
            self.sock.close()

    def add_peer(self, addr):
        if addr not in self.peers:
            self.peers.append(addr)

    # ---------------------------------------------------------------- tx
    def _wire(self, typ, body):
        self.seq += 1
        env = {'v': 1, 't': typ, 'src': self.id, 'seq': self.seq, 'ts': round(self.clock(), 3), 'b': body}
        raw = json.dumps(env, sort_keys=True, separators=(',', ':')).encode()
        pkt = MAGIC + self.identity.sign(raw) + raw
        return pkt

    def _tx(self, pkt, repeat=1):
        if len(pkt) > MAX_PKT:
            self.stats['oversize'] += 1
            return False
        for _ in range(repeat):
            for p in self.peers:
                self.sock.sendto(pkt, p)
            for b in self.bcast:
                try:
                    self.sock.sendto(pkt, (b, self.port))
                except OSError:
                    pass                                       # no broadcast route (e.g. loopback-only test host)
            self.stats['tx'] += 1
        return True

    def send_hello(self):
        return self._tx(self._wire('HELLO', {'pk': self.identity.public_key.hex(), 'cert': self._cert.hex()}))

    def broadcast_dag(self, max_nodes=20):
        """Gossip nodes not sent yet, OLDEST first (parents before children so receivers rarely see orphans)."""
        n = 0
        for nid, node in sorted(self.d.dag.nodes.items(), key=lambda kv: kv[1].index):
            if nid in self.sent_ids or node.signature is None:
                continue
            if self._tx(self._wire('DAGNODE', {'node': node_to_dict(node)})):
                self.sent_ids.add(nid)
                n += 1
            if n >= max_nodes:
                break
        return n

    def last_gasp(self, reason, pos, battery, repeat=3):
        """Final burst before the drone is lost: position, reason and the newest signed ledger nodes."""
        newest = [n for n in sorted(self.d.dag.nodes.values(), key=lambda n: -n.index) if n.signature][:3]
        body = {'pos': [round(pos[0], 2), round(pos[1], 2)], 'reason': str(reason)[:60], 'bat': round(float(battery), 1),
                'tips': sorted(self.d.dag.tips)[:4], 'nodes': [node_to_dict(n) for n in newest]}
        pkt = self._wire('LASTGASP', body)
        if len(pkt) > MAX_PKT:                                  # shrink: fewer nodes, never drop the position
            body['nodes'] = body['nodes'][:1]
            pkt = self._wire('LASTGASP', body)
        return self._tx(pkt, repeat=repeat)

    def tick(self, dt):
        self._t_gossip += dt
        if self._t_gossip >= self.gossip_period:
            self._t_gossip = 0.0
            self.send_hello()
            self.broadcast_dag()

    # ---------------------------------------------------------------- rx
    def _loop(self):
        while self._run:
            try:
                data, addr = self.sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                return
            self.handle(data)

    def handle(self, data):
        if len(data) < len(MAGIC) + 64 + 2 or not data.startswith(MAGIC) or len(data) > MAX_PKT + 2:
            return
        sig, raw = data[4:68], data[68:]
        try:
            env = json.loads(raw)
            src, typ, seq, ts, body = str(env['src']), env['t'], int(env['seq']), float(env['ts']), env['b']
        except Exception:
            return
        if src == self.id:
            return
        now = self.clock()
        win = self.rate.setdefault(src, [now, 0])
        if now - win[0] >= 1.0:
            win[0], win[1] = now, 0
        win[1] += 1
        if win[1] > RATE_PER_S:
            self.stats['rate'] += 1
            return
        if typ == 'HELLO':                                       # key learning: authority certificate, verified against the trust anchor
            try:
                pk, cert = bytes.fromhex(body['pk']), bytes.fromhex(body['cert'])
            except Exception:
                return
            if not (self.trust.register(src, pk, cert) and verify_signature(pk, raw, sig)):
                self.stats['bad_sig'] += 1
                return
        pk = self.trust.public_key(src)
        if pk is None:
            self.stats['unknown_key'] += 1
            return
        if not verify_signature(pk, raw, sig):
            self.stats['bad_sig'] += 1
            return
        if abs(now - ts) > SKEW_S:
            self.stats['skew'] += 1
            return
        if seq <= self.rx_seq.get(src, 0) and typ != 'LASTGASP':
            self.stats['replay'] += 1
            return
        self.rx_seq[src] = max(seq, self.rx_seq.get(src, 0))
        self.stats['rx'] += 1
        if typ == 'DAGNODE':
            self._merge([body['node']], src)
        elif typ == 'LASTGASP':
            first = src not in self.last_gasps
            self.last_gasps[src] = {'pos': body['pos'], 'reason': body['reason'], 'bat': body['bat'], 't': ts, 'tips': body['tips']}
            self._merge(body.get('nodes', []), src)
            if first and self.on_last_gasp:
                self.on_last_gasp(src, self.last_gasps[src])

    def _merge(self, node_dicts, src):
        try:
            nodes = {}
            for nd in node_dicts:
                n = node_from_dict(nd)
                nodes[n.id] = n
            pool = dict(self.orphans); pool.update(nodes)
            res = self.d.dag.merge(_Bag(pool), source_id=src)
            self.orphans = {k: v for k, v in pool.items() if k not in self.d.dag.nodes}
            if len(self.orphans) > 500:
                self.orphans = dict(list(self.orphans.items())[-500:])
        except Exception:
            self.stats['rejected'] += 1
            return
        self.stats['merged'] += res.get('accepted', 0)
        self.stats['rejected'] += res.get('rejected', 0)
        if self.on_event:
            self.on_event(src, res)
