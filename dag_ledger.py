import hashlib
import json
import random
import time as pytime


def _canonical(index, author, timestamp, parent_ids, event):
    """Deterministic byte-encoding jo hash (aur signature) cover karta hai: index, author,
    timestamp, parents, event — kuch bhi badlo to hash badal jaata hai."""
    return json.dumps(
        [index, author, timestamp, sorted(parent_ids), event], separators=(",", ":"), ensure_ascii=True,
    ).encode()


class DAGNode:
    """Ek single event/transaction — DAG mein ek node.

    BUGFIX (1): id pehle random.randint/getrandbits tha (collision + data-loss-on-merge risk,
    aur kisi bhi attacker ke liye guessable/forgeable). Ab id = index + content-hash prefix.
    BUGFIX (2): hash unkeyed tha — koi bhi sahi SHA-256 ke saath fake event bana sakta tha.
    Ab node `author` aur `signature` (Ed25519, crypto_identity.py) carry karta hai; hash
    author ko cover karta hai, signature hash ko. Unsigned nodes sirf legacy baseline
    `DAGLedger` mein chalte hain.
    """
    def __init__(self, index, event, parent_ids, timestamp=None, author=None, signature=None):
        self.index = index
        self.event = event
        self.parent_ids = list(parent_ids)  # genesis ke liye [], baaki ke liye 1-2 parent IDs
        self.timestamp = timestamp if timestamp is not None else round(pytime.time(), 3)
        self.author = None if author is None else str(author)
        self.signature = signature          # bytes ya None
        self.hash = self._compute_hash()
        self.id = f"{index}_{self.hash[:16]}"

    def _compute_hash(self):
        return hashlib.sha256(_canonical(self.index, self.author, self.timestamp, self.parent_ids, self.event)).hexdigest()

    def sign_with(self, identity):
        """Node ko author ke private key se sign karo (author field identity.drone_id hona chahiye)."""
        assert self.author == identity.drone_id, "author must match signer identity"
        self.signature = identity.sign(bytes.fromhex(self.hash))
        return self


def make_genesis():
    """Shared, deterministic genesis — har drone ka genesis IDENTICAL hai (pehle har drone ka
    alag random genesis tha, to merged DAG mein 15 alag roots bante the)."""
    return DAGNode(0, "MISSION_START", parent_ids=[], timestamp=0.0)


GENESIS_ID = make_genesis().id


class DAGLedger:
    """
    Tangle-jaisa DAG ledger — har drone apna khud ka DAG maintain karta hai.
    Naya event 2 purane 'tips' (jo abhi tak kisi aur se approve nahi hue)
    ko select karke unse link hota hai. Jitne zyada events kisi purane
    event ko (directly/indirectly) approve karte hain, uska confirmation
    weight utna zyada — koi central authority validate nahi karti.

    NOTE: ye BASELINE (unsigned, blind-merge) ledger hai — benchmark comparison ke liye
    rakha gaya hai. Real mission mein dag_consensus.ConsensusDAGLedger use hota hai.
    """
    def __init__(self):
        self.nodes = {}   # id -> DAGNode
        genesis = make_genesis()
        self.nodes[genesis.id] = genesis
        self.tips = {genesis.id}   # abhi tak koi isse approve nahi karta

    def get_tips_for_new_event(self):
        """2 random tips select karo jo naya event approve karega (Tangle ka tip-selection)."""
        available = sorted(self.tips)
        if len(available) == 0:
            return []
        if len(available) == 1:
            return [available[0]]
        return random.sample(available, 2)

    def _make_node(self, index, event, parents):
        return DAGNode(index, event, parents)

    def add_event(self, event):
        """Naya event add karo — automatically 2 tips ko approve karega."""
        parents = self.get_tips_for_new_event()
        new_index = max(n.index for n in self.nodes.values()) + 1
        node = self._make_node(new_index, event, parents)
        self._attach(node)
        return node

    def _attach(self, node):
        self.nodes[node.id] = node
        for p in node.parent_ids:       # parents ab tips nahi rahe (unhe approve kar diya gaya)
            self.tips.discard(p)
        if not any(node.id in n.parent_ids for n in self.nodes.values()):
            self.tips.add(node.id)

    def compute_confirmation_weight(self, node_id):
        """
        Kitne nodes (directly/indirectly) is node ko approve karte hain —
        BFS/graph traversal se. Zyada weight = zyada trustworthy.
        """
        children = {}
        for nid, n in self.nodes.items():
            for p in n.parent_ids:
                children.setdefault(p, []).append(nid)
        weight = 0
        visited = set()
        stack = list(children.get(node_id, []))
        while stack:
            current = stack.pop()
            if current in visited:
                continue
            visited.add(current)
            weight += 1
            stack.extend(children.get(current, []))
        return weight

    def validate_node(self, node_id):
        """Hash-integrity check — agar node tamper hua hai to hash recompute karke mismatch milega."""
        node = self.nodes.get(node_id)
        if node is None:
            return False
        return node._compute_hash() == node.hash

    def validate_full_dag(self):
        """Poore DAG ki integrity check — koi bhi node tamper hua ho to False."""
        for node_id in self.nodes:
            if not self.validate_node(node_id):
                return False
        return True

    def merge(self, other_dag):
        """BASELINE: blind merge (koi validation nahi) — hardened version dag_consensus mein hai."""
        for node_id, node in other_dag.nodes.items():
            if node_id not in self.nodes:
                self.nodes[node_id] = node
                for p in node.parent_ids:
                    self.tips.discard(p)
                if not any(node_id in n.parent_ids for n in self.nodes.values()):
                    self.tips.add(node_id)

    def size(self):
        return len(self.nodes)
