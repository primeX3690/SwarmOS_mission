"""
ops/meshroute.py — multi-hop routing for a large infrastructure-less swarm (100+ drones): graph model, OLSR-style multipoint relays
(MPR), link-state shortest-path unicast, and a discrete-event radio simulator with half-duplex + collision + loss.

Why this exists: naive flooding (everyone re-broadcasts) causes a broadcast storm at 100 nodes: collisions, wasted airtime, lost alerts.
MPR flooding lets only a small, provably-covering subset of neighbours relay. "Zero latency" is physically impossible; what is
engineered and measured here is end-to-end latency = hops x (airtime + MAC backoff), delivery ratio and airtime cost.
"""
import heapq
import math
import random
from collections import deque


def random_geometric_graph(n, side, radio_range, seed=0, tries=200):
    """n nodes uniformly in a side x side square, edge if distance <= radio_range. Re-samples until connected."""
    rng = random.Random(seed)
    for _ in range(tries):
        pos = [(rng.uniform(0, side), rng.uniform(0, side)) for _ in range(n)]
        nb = [[j for j in range(n) if j != i and math.dist(pos[i], pos[j]) <= radio_range] for i in range(n)]
        if is_connected(nb):
            return pos, nb
    raise RuntimeError("could not build a connected graph; increase radio_range")


def is_connected(nb):
    seen, dq = {0}, deque([0])
    while dq:
        for j in nb[dq.popleft()]:
            if j not in seen:
                seen.add(j)
                dq.append(j)
    return len(seen) == len(nb)


def select_mprs(i, nb):
    """Greedy OLSR multipoint-relay selection: smallest subset of i's neighbours that covers every 2-hop neighbour."""
    one = set(nb[i])
    two = set(k for j in one for k in nb[j]) - one - {i}
    mprs, uncovered = set(), set(two)
    for t in list(two):                                   # neighbours that are the ONLY way to reach some 2-hop node
        cands = [j for j in one if t in nb[j]]
        if len(cands) == 1:
            mprs.add(cands[0])
    for j in mprs:
        uncovered -= set(nb[j])
    while uncovered:
        best = max(one - mprs, key=lambda j: len(uncovered & set(nb[j])))
        mprs.add(best)
        uncovered -= set(nb[best])
    return mprs


def shortest_path(src, dst, nb):
    prev, dq = {src: None}, deque([src])
    while dq:
        u = dq.popleft()
        if u == dst:
            break
        for v in nb[u]:
            if v not in prev:
                prev[v] = u
                dq.append(v)
    if dst not in prev:
        return None
    path, u = [], dst
    while u is not None:
        path.append(u)
        u = prev[u]
    return path[::-1]


class RadioSim:
    """Half-duplex shared-medium radio. A reception at j is lost if any other transmission audible at j (or j itself) overlaps in time."""

    def __init__(self, nb, bitrate_bps, backoff_s, loss=0.02, seed=0):
        self.nb, self.rate, self.backoff, self.loss = nb, bitrate_bps, backoff_s, loss
        self.rng = random.Random(seed)

    def airtime(self, nbytes):
        return nbytes * 8.0 / self.rate

    def _run(self, events, on_rx, nbytes):
        """events: heap of (t, node). Each entry = node starts a transmission at t."""
        air, txs, tx_count = self.airtime(nbytes), [], 0
        pending = []
        while events or pending:
            if events and (not pending or events[0][0] <= pending[0][0]):
                t, node = heapq.heappop(events)
                txs.append((t, t + air, node))
                heapq.heappush(pending, (t + air, node, t))
                tx_count += 1
            else:
                t_end, node, t_start = heapq.heappop(pending)
                for j in self.nb[node]:
                    clash = any(o_src != node and o_end > t_start and o_start < t_end and (o_src == j or o_src in self.nb[j])
                                for o_start, o_end, o_src in txs)
                    if not clash and self.rng.random() >= self.loss:
                        on_rx(j, node, t_end, events)
        return tx_count

    def flood(self, src, nbytes=256, strategy='mpr', mprs=None, p_gossip=0.65, repeats=1):
        """Broadcast one message from src. Returns (reach_time per node, tx_count).
        repeats=2 ('mpr2'): every relay (and the source) transmits twice with independent backoff -> covers collisions/frame loss."""
        if strategy == 'mpr2':
            strategy, repeats = 'mpr', 2
        reach = {src: 0.0}
        heap = [(k * self.backoff + self.rng.uniform(0.0, self.backoff) * (k > 0), src) for k in range(repeats)]
        heapq.heapify(heap)
        sel = mprs or {}

        def on_rx(j, frm, t, events):
            if j in reach:
                return
            reach[j] = t
            relay = (strategy == 'naive' or (strategy == 'gossip' and self.rng.random() < p_gossip) or
                     (strategy == 'mpr' and j in sel.get(frm, set())))
            if relay:
                for k in range(repeats):
                    heapq.heappush(events, (t + k * self.backoff + self.rng.uniform(0.0, self.backoff), j))
        txc = self._run(heap, on_rx, nbytes)
        return reach, txc

    def unicast(self, path, nbytes=256, retries=3):
        """Hop-by-hop transmission along `path` with per-hop retry (ACK modelled as success of the data frame). -> (latency, tx_count) or (None, tx)."""
        t, txc = 0.0, 0
        for a, b in zip(path, path[1:]):
            for _ in range(retries + 1):
                t += self.rng.uniform(0.0, self.backoff) + self.airtime(nbytes)
                txc += 1
                if self.rng.random() >= self.loss:
                    break
            else:
                return None, txc
        return t, txc
