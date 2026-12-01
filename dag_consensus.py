"""
dag_consensus.py — SwarmOS Consensus Hardening Layer (signed DAG)
==================================================================
Baseline dag_ledger.py ek real Tangle-jaisa DAG hai, lekin do gaps the:

  1. merge() har incoming node ko BLINDLY accept karta tha.
  2. Hash unkeyed tha: koi bhi attacker apna fake event sahi SHA-256 ke saath bana sakta
     tha — hash-check use pakad hi nahi sakta.

ConsensusDAGLedger ab:
  * Har node pe Ed25519 signature verify karta hai (author ki public key mission authority
    ke certificate se trusted honi chahiye) — "hash sahi hai" kaafi nahi, "ye author ne
    sign kiya" zaroori hai.
  * Validate-before-accept: invalid node kabhi DAG mein enter nahi hota.
  * Parent-closure: jis node ke parents abhi nahi mile, wo accept nahi hota (orphan).
  * Per-source reputation + quarantine (3 strikes) — drone.compromised se linked.
  * Quorum tie-break (confirmation-weight) conflicting versions ke liye.

Limit (honest): compromised drone jiske paas VALID key hai, wo valid-signed jhooth likh
sakta hai — signature authenticity deta hai, truthfulness nahi. Uske liye reputation +
quorum hai, aur key revoke (authority) hai.
"""
import time as pytime

from dag_ledger import DAGLedger, DAGNode, GENESIS_ID, make_genesis
from crypto_identity import get_default_authority, verify_signature

MAX_FUTURE_SKEW_S = 30.0


class ConsensusDAGLedger(DAGLedger):
    def __init__(self, owner_id=None, authority=None):
        super().__init__()
        self.owner_id = owner_id
        self.authority = authority if authority is not None else get_default_authority()
        self.identity = self.authority.enroll(owner_id) if owner_id is not None else None
        self.reputation = {}       # source_drone_id -> int (negative = bad)
        self.quarantined = set()   # source_drone_id jinke events ab reject hote hain
        self.rejected_count = 0
        self.reject_reasons = {}
        self.revoked = {}          # author_id -> since (trust.py quorum-revoked keys; new nodes with ts >= since rejected)

    # -- signed local writes ---------------------------------------------------
    def _make_node(self, index, event, parents):
        if self.identity is None:
            raise ValueError("ConsensusDAGLedger needs owner_id to sign events")
        node = DAGNode(index, event, parents, author=self.identity.drone_id)
        return node.sign_with(self.identity)

    # -- node admission (the door) ------------------------------------------------
    def revoke(self, author_id, since):
        """trust.RevocationCert verify hone ke baad. Purani history valid rehti hai; naye nodes (ts >= since) reject."""
        self.revoked[str(author_id)] = since
        self.quarantined.add(str(author_id))

    def check_node(self, node_id, node, enforce_revocation=True):
        """(ok, reason). Hash + id binding + author trust + Ed25519 signature (+ key revocation for NEW admissions)."""
        if node.id != node_id:
            return False, "id-mismatch"
        if node._compute_hash() != node.hash:
            return False, "bad-hash"
        if node.id == GENESIS_ID:
            return True, "genesis"
        if node.author is None or node.signature is None:
            return False, "unsigned"
        pub = self.authority.trust.public_key(node.author)
        if pub is None:
            return False, "unknown-author"
        if not verify_signature(pub, bytes.fromhex(node.hash), node.signature):
            return False, "bad-signature"
        if enforce_revocation and node.author in self.revoked and node.timestamp >= self.revoked[node.author]:
            return False, "revoked-key"
        if node.timestamp > pytime.time() + MAX_FUTURE_SKEW_S:
            return False, "future-timestamp"
        return True, "ok"

    def validate_node(self, node_id):
        node = self.nodes.get(node_id)
        return node is not None and self.check_node(node_id, node, enforce_revocation=False)[0]

    def validate_full_dag(self):
        for node_id, node in self.nodes.items():
            if not self.check_node(node_id, node, enforce_revocation=False)[0]:
                return False
            for p in node.parent_ids:
                par = self.nodes.get(p)
                if par is None or par.index >= node.index:
                    return False
        return True

    # -- reputation ----------------------------------------------------------------
    def _penalize(self, source_id, amount=1):
        self.reputation[source_id] = self.reputation.get(source_id, 0) - amount
        if self.reputation[source_id] <= -3:
            self.quarantined.add(source_id)

    def _reward(self, source_id, amount=1):
        self.reputation[source_id] = self.reputation.get(source_id, 0) + amount

    # -- hardened merge ---------------------------------------------------------------
    def merge(self, other_dag, source_id=None):
        if source_id in self.quarantined:
            self.rejected_count += len(other_dag.nodes)
            return {"accepted": 0, "rejected": len(other_dag.nodes), "orphaned": 0}

        rejected = 0
        valid = []
        for node_id, node in other_dag.nodes.items():
            if node_id in self.nodes:
                continue
            ok, reason = self.check_node(node_id, node)
            if not ok:
                rejected += 1
                self.rejected_count += 1
                self.reject_reasons[reason] = self.reject_reasons.get(reason, 0) + 1
                if source_id is not None and reason != "revoked-key":     # honest relay ko revoked author ke node forward karne pe saza nahi
                    self._penalize(source_id)
                continue
            valid.append(node)

        # parent-closure: out-of-order nodes ko multi-pass mein attach karo
        accepted = 0
        progress = True
        while valid and progress:
            progress = False
            rest = []
            for node in valid:
                if all(p in self.nodes for p in node.parent_ids):
                    self._attach(node)
                    accepted += 1
                    progress = True
                else:
                    rest.append(node)
            valid = rest

        if source_id is not None and rejected == 0 and accepted > 0:
            self._reward(source_id)
        return {"accepted": accepted, "rejected": rejected, "orphaned": len(valid)}

    # -- quorum conflict resolution ---------------------------------------------------------
    def resolve_conflict(self, node_ids):
        """Conflicting versions mein se jiska confirmation-weight sabse zyada wahi winner."""
        weights = {nid: self.compute_confirmation_weight(nid) for nid in node_ids if nid in self.nodes}
        if not weights:
            return None
        return max(weights, key=weights.get)


def sync_dags_hardened(drone_a, drone_b):
    """mesh_comms.sync_dags ka drop-in replacement — signature + reputation aware."""
    drone_a.dag.merge(drone_b.dag, source_id=drone_b.id)
    drone_b.dag.merge(drone_a.dag, source_id=drone_a.id)

    # quarantine consensus se drone.compromised flag (sticky OR — flicker nahi hota)
    if hasattr(drone_b.dag, "quarantined") and drone_a.id in drone_b.dag.quarantined:
        drone_a.compromised = True
    if hasattr(drone_a.dag, "quarantined") and drone_b.id in drone_a.dag.quarantined:
        drone_b.compromised = True


# ---------------------------------------------------------------------------
# Attack simulation helpers (demo + tests) — 'hacker' ke paas koi enrolled key NAHI hai
# ---------------------------------------------------------------------------
def inject_forged_event(victim_drone, event="UNAUTHORIZED_CMD: DISARM_ALL", claimed_author=None):
    """
    Attacker `victim_drone` ke ledger mein ek fake event daalta hai jiska hash BILKUL SAHI hai
    (attacker SHA-256 khud compute kar sakta hai) lekin uske paas author ki private key nahi,
    isliye signature missing/invalid hai. Baseline DAGLedger ise accept kar leta hai (hash valid);
    ConsensusDAGLedger reject karta hai.
    """
    ledger = victim_drone.dag
    parents = sorted(ledger.tips)[:2]
    index = max(n.index for n in ledger.nodes.values()) + 1
    author = claimed_author if claimed_author is not None else victim_drone.id
    node = DAGNode(index, event, parents, author=author)          # hash sahi
    node.signature = b"\x00" * 64                                  # forged / garbage signature
    ledger.nodes[node.id] = node
    ledger.tips.add(node.id)
    for p in parents:
        ledger.tips.discard(p)
    return node


# ---------------------------------------------------------------------------
# Self-test
# ---------------------------------------------------------------------------
if __name__ == "__main__":
    class _D:
        def __init__(self, i, dag):
            self.id, self.dag, self.compromised = i, dag, False

    print("=== Baseline: forged event with CORRECT hash ===")
    a, b = _D("A", DAGLedger()), _D("B", DAGLedger())
    inject_forged_event(b)
    a.dag.merge(b.dag)
    print(f"  baseline accepted forged node: {a.dag.size() == 2}  validate_full_dag()={a.dag.validate_full_dag()}  <- hash check kuch nahi pakadta")

    print("\n=== Hardened: signature check at the door ===")
    ca, cb = _D("A", ConsensusDAGLedger("A")), _D("B", ConsensusDAGLedger("B"))
    ca.dag.add_event("LAUNCH_A"); cb.dag.add_event("LAUNCH_B")
    inject_forged_event(cb)
    print("  merge:", ca.dag.merge(cb.dag, source_id="B"), "reasons:", ca.dag.reject_reasons)
    print("  A validate_full_dag():", ca.dag.validate_full_dag())
