"""
trust.py — Captured-drone defence: Reputation + Quorum voting + Key Revocation  (brief point K / L)
====================================================================================================
Problem: Ed25519 signature batata hai KISNE likha, ye nahi ki SACH hai. Dushman ke haath laga drone (valid key)
signed jhooth bhej sakta hai. Teen layers:

 1. Reputation (har drone apne observers se, local & decentralized)
      * PLAUSIBILITY: peer ke claimed position vs mere apne relative measurement (UWB range) — tolerance dono ki
        nav-uncertainty se (honest drone kabhi flag nahi hota, captured jhootha claim flag hota hai)
      * bad signature = turant bhaari penalty; consistent behaviour = slow recovery
 2. Quorum (bina master): suspicion threshold cross hone par drone signed RevocationVote deta hai. Revocation tabhi
      valid jab >= quorum distinct, enrolled, non-target voters ke valid signatures hon (BFT: n >= 3f+1, quorum = 2f+1,
      kam se kam 3). f colluding/captured drones (f < quorum) kisi honest drone ko revoke nahi kar sakte.
 3. Key revocation: RevocationCert apne andar saare votes carry karta hai => koi bhi drone use INDEPENDENTLY verify
      karke apply karta hai (gossip karne wale pe trust nahi chahiye). Revoked author ke NAYE nodes
      (timestamp >= cert.since) ConsensusDAGLedger reject karta hai; purani valid history intact rehti hai.

Corroboration: koi bhi high-impact claim (threat detection, 'drone lost') tabhi CONFIRMED jab k = f+1 independent
signers ek hi baat kahein — akela captured drone threat 'invent' ya 'hide' nahi kar sakta.

HONEST LIMITS: 'since' (effective time) votes ka median hai; attacker backdated timestamps se purani history mein
likh sakta hai (cert.since se pehle ke timestamp accept hote hain). >= quorum colluders poora scheme tod dete hain.
Plausibility sirf un claims pe kaam karta hai jo physically cross-check ho sakte hain (position, range).
"""
import math
import statistics

from crypto_identity import get_default_authority, verify_signature

SUSPECT_THRESHOLD = 5.0
PEN_IMPLAUSIBLE = 1.0
PEN_BAD_SIG = 3.0
REWARD_CONSISTENT = 0.2


def bft_params(n, f_max=None):
    """n enrolled drones -> (f, quorum). Quorum 2f+1 (>=3), capped at n-1 (target vote nahi karta).
    f_max = threat-model design choice ('swarm tolerates up to f_max captured drones'). Spread-out swarms can't gather a
    global 2f+1 of a big roster (UWB witnesses are local), so ops uses a small f_max (default 1 => quorum 3)."""
    f = max(0, (n - 1) // 3)
    if f_max is not None:
        f = min(f, int(f_max))
    q = max(2 * f + 1, 3)
    return f, min(q, max(1, n - 1))


def _vote_payload(target, voter, since):
    return f"SWARMOS-REVOKE|{target}|{voter}|{since:.3f}".encode()


class RevocationVote:
    def __init__(self, target, voter, since, signature):
        self.target, self.voter, self.since, self.signature = str(target), str(voter), float(since), signature

    @classmethod
    def create(cls, identity, target, since):
        v = cls(target, identity.drone_id, since, b"")
        v.signature = identity.sign(_vote_payload(v.target, v.voter, v.since))
        return v

    def valid(self, trust_store):
        pub = trust_store.public_key(self.voter)
        return pub is not None and verify_signature(pub, _vote_payload(self.target, self.voter, self.since), self.signature)


class RevocationCert:
    def __init__(self, target, votes):
        self.target = str(target)
        self.votes = list(votes)
        self.since = statistics.median(v.since for v in votes) if votes else 0.0

    def verify(self, trust_store, roster_size, f_max=None):
        """Independent verification — gossiper pe trust nahi."""
        _, quorum = bft_params(roster_size, f_max)
        voters = set()
        for v in self.votes:
            if v.target != self.target or v.voter == self.target or v.voter in voters:
                continue
            if v.valid(trust_store):
                voters.add(v.voter)
        return len(voters) >= quorum

    def to_event(self):
        return f"KEY_REVOKED|{self.target}|since={self.since:.1f}|votes={len(self.votes)}"


class Corroboration:
    """k independent signers ke bina koi claim CONFIRMED nahi."""
    def __init__(self, k):
        self.k = k
        self.claims = {}

    def add(self, signer, claim_key, revoked=()):
        if signer in revoked:
            return False
        s = self.claims.setdefault(claim_key, set())
        s.add(str(signer))
        return len(s) >= self.k

    def confirmed(self, claim_key):
        return len(self.claims.get(claim_key, ())) >= self.k


class TrustManager:
    """Ek drone ka trust brain (har drone ka apna). ledger = us drone ka ConsensusDAGLedger."""
    def __init__(self, drone_id, ledger, authority=None, threshold=SUSPECT_THRESHOLD, f_max=None):
        self.f_max = f_max
        self.id = str(drone_id)
        self.ledger = ledger
        self.authority = authority or get_default_authority()
        self.identity = self.authority.enroll(self.id)
        self.threshold = threshold
        self.score = {}                # peer -> suspicion
        self.votes = {}                # target -> {voter: vote}
        self.since = {}                # peer -> first-suspicion time
        self.my_votes = set()
        self.certs = {}                # target -> cert
        self.log = []

    def roster_size(self):
        return len(self.authority.trust._keys)

    # -- evidence --------------------------------------------------------------
    def _bump(self, peer, amount, now):
        peer = str(peer)
        if amount > 0:
            self.since.setdefault(peer, now)
        self.score[peer] = max(0.0, self.score.get(peer, 0.0) + amount)
        if self.score[peer] == 0.0:
            self.since.pop(peer, None)

    def observe_position_claim(self, peer, claimed_xz, my_xz, measured_range, tol, now=0.0):
        """peer ne apni position claim ki; maine UWB/vision se range naapi. Mismatch > tol => implausible."""
        claimed_range = math.hypot(claimed_xz[0] - my_xz[0], claimed_xz[1] - my_xz[1])
        if abs(claimed_range - measured_range) > tol:
            self._bump(peer, PEN_IMPLAUSIBLE, now)
            return False
        self._bump(peer, -REWARD_CONSISTENT, now)
        return True

    def observe_bad_signature(self, peer, now=0.0):
        self._bump(peer, PEN_BAD_SIG, now)

    def suspicion(self, peer):
        return self.score.get(str(peer), 0.0)

    def is_revoked(self, peer):
        return str(peer) in self.ledger.revoked

    # -- voting ------------------------------------------------------------------
    def maybe_vote(self, peer, now):
        peer = str(peer)
        if peer == self.id or peer in self.my_votes or self.is_revoked(peer):
            return None
        if self.suspicion(peer) < self.threshold:
            return None
        vote = RevocationVote.create(self.identity, peer, self.since.get(peer, now))
        self.my_votes.add(peer)
        self.receive_vote(vote)
        return vote

    def receive_vote(self, vote):
        if vote.voter in self.ledger.revoked or vote.voter == vote.target:
            return None
        if not vote.valid(self.authority.trust):
            return None
        bucket = self.votes.setdefault(vote.target, {})
        bucket.setdefault(vote.voter, vote)
        cert = RevocationCert(vote.target, list(bucket.values()))
        if self.receive_cert(cert):
            return cert
        return None

    def receive_cert(self, cert):
        if cert.target == self.id:
            return False                                  # a drone can't be talked into revoking itself locally
        if cert.target in self.ledger.revoked:
            return True
        if not cert.verify(self.authority.trust, self.roster_size(), self.f_max):
            return False
        self.ledger.revoke(cert.target, cert.since)
        self.certs[cert.target] = cert
        self.log.append(cert.to_event())
        return True


def gossip(a, b):
    """Do TrustManagers mesh-link pe votes + certs exchange karte hain (dono directions)."""
    for x, y in ((a, b), (b, a)):
        for cert in list(x.certs.values()):
            y.receive_cert(cert)
        for target, bucket in list(x.votes.items()):
            for vote in list(bucket.values()):
                y.receive_vote(vote)
