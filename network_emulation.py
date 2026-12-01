import random
import time as pytime


class PendingSync:
    """Ek pending mesh-sync jo abhi 'in-flight' hai — real network delay simulate karta hai."""
    def __init__(self, drone_a, drone_b, deliver_at):
        self.drone_a = drone_a
        self.drone_b = drone_b
        self.deliver_at = deliver_at


class NetworkEmulator:
    """
    Real wireless mesh network ke 2 sabse common imperfections simulate
    karta hai: latency (data turant nahi pahunchta) aur packet loss
    (kabhi data corrupt/lost ho jaata hai). Isse mesh-sync 'instant aur
    perfect' na hoke, real network jaisa unpredictable dikhta hai.
    """
    def __init__(self):
        self.pending = []
        self.stats = {'sent': 0, 'delivered': 0, 'lost': 0}

    def request_sync(self, drone_a, drone_b, latency_min, latency_max, loss_chance):
        self.stats['sent'] += 1

        if random.random() < loss_chance:
            self.stats['lost'] += 1
            return  # packet lost — sync is baar hoga hi nahi

        delay = random.uniform(latency_min, latency_max)
        deliver_at = pytime.time() + delay
        self.pending.append(PendingSync(drone_a, drone_b, deliver_at))

    def drop_drone(self, drone):
        """BUGFIX: destroy ho chuke drone ke pending syncs ko hata do — warna deliver hone par
        dead entity pe sync_function chalta tha."""
        self.pending = [p for p in self.pending if p.drone_a is not drone and p.drone_b is not drone]

    def process(self, sync_function, link_ok=None):
        """Har frame check karo kaunse pending syncs ab deliver hone ka time aa gaya.
        `link_ok(a, b)` diya ho to deliver ke waqt link abhi bhi up hona chahiye — in-flight
        packet jo link toot jaane (range / jamming) ke baad pahunche, lost maana jaata hai."""
        now = pytime.time()
        still_pending = []

        for p in self.pending:
            if now >= p.deliver_at:
                if link_ok is not None and not link_ok(p.drone_a, p.drone_b):
                    self.stats['lost'] += 1
                    continue
                sync_function(p.drone_a, p.drone_b)
                self.stats['delivered'] += 1
            else:
                still_pending.append(p)

        self.pending = still_pending

    def get_reliability_percent(self):
        if self.stats['sent'] == 0:
            return 100.0
        return round((self.stats['delivered'] / self.stats['sent']) * 100, 1)


# ---------------------------------------------------------------------------
# Mesh-comms primitives (replace the missing mesh_comms.py)
#   sync_dags(a, b)                 BASELINE blind two-way merge (no validation) — benchmark comparison only
#   hacker_inject_fake_dag_node(d)  tampered node (hash broken) put into d's ledger — attack simulation
# Hardened path = dag_consensus.sync_dags_hardened (signature + reputation at the door).
# ---------------------------------------------------------------------------
def sync_dags(drone_a, drone_b):
    drone_a.dag.merge(drone_b.dag)
    drone_b.dag.merge(drone_a.dag)


def hacker_inject_fake_dag_node(drone, event="FAKE: injected by attacker"):
    from dag_ledger import DAGNode
    ledger = drone.dag
    parents = sorted(ledger.tips)[:2]
    index = max(n.index for n in ledger.nodes.values()) + 1
    node = DAGNode(index, event, parents, author=drone.id)
    node.event = "TAMPERED: " + str(event)            # content changed AFTER hashing -> hash mismatch
    ledger.nodes[node.id] = node
    ledger.tips.add(node.id)
    for p in parents:
        ledger.tips.discard(p)
    return node
