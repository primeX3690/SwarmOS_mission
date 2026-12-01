"""
evidence.py — photo / video evidence: capture on a problem, store, and forward to the operator / command center
================================================================================================================
CORE module (shipped in civilian AND defence builds — same behaviour in both profiles).

Problem it solves
  * A drone meets a problem (anomaly: track obstruction, crack, survivor, intruder ... or its own fault: low battery, GNSS lost,
    blocked route) -> it captures a PHOTO (and a short VIDEO for critical kinds) with pose + time + reason.
  * If the command center is out of range / ground link jammed -> the item is STORED on the drone (bounded store, eviction policy)
    and sent the moment the drone is back inside the command center's radius (store-and-forward, resumable chunks).
  * Integrity: sha256 of the payload goes into the drone's signed DAG ledger at capture time (so it also spreads over the mesh);
    the operator inbox re-hashes the reassembled file and rejects a mismatch.
  * Bandwidth-aware: a tiny THUMBNAIL (stage 'thumb') is sent first so the operator sees the incident within a second,
    the full photo / video follows. Critical items jump the queue.

Real hardware: `payload` is the JPEG / H.264 clip from the camera pipeline (hw/vision.py). In simulation payloads are deterministic
pseudo-bytes of realistic size (`SIM_SIZES`), so queueing / bandwidth / resume behaviour is exercised without a camera.
"""
import hashlib
from dataclasses import dataclass, field

CHUNK = 1024
SIM_SIZES = {'thumb': 12_000, 'photo': 250_000, 'video': 3_000_000}
PRIORITY = {'critical': 0, 'high': 1, 'normal': 2}
CRITICAL_KINDS = {'survivor', 'track_obstruction', 'trespasser', 'intruder', 'hostile_uav', 'fire', 'gas_leak', 'person_in_zone',
                  'slope_instability', 'hot_axle', 'conductor_damage', 'pipeline_leak', 'crack'}


def sim_payload(eid, kind, size=None):
    """Deterministic pseudo-bytes (stand-in for a camera frame/clip)."""
    n = size if size is not None else SIM_SIZES[kind]
    seed = hashlib.sha256(eid.encode()).digest()
    block = (seed * (CHUNK // len(seed) + 1))[:CHUNK]
    return (block * (n // CHUNK + 1))[:n]


@dataclass
class EvidenceItem:
    eid: str
    kind: str                       # 'photo' | 'video'
    reason: str                     # e.g. 'ANOMALY:crack' | 'FAULT:LOW_BATTERY'
    drone_id: str
    t: float
    pos: tuple
    priority: int
    sha256: str
    size: int
    payload: bytes = field(repr=False, default=b'')
    thumb_sent: bool = False
    sent: int = 0                   # bytes of the FULL payload already delivered (resume point)
    thumb_bytes: int = 0
    done: bool = False


class EvidenceStore:
    def __init__(self, drone_id, max_bytes=256 * 1024 * 1024):
        self.drone_id = str(drone_id)
        self.max_bytes = max_bytes
        self.items = []
        self.seq = 0
        self.evicted = 0

    def used(self):
        return sum(len(i.payload) for i in self.items if not i.done)

    def capture(self, kind, reason, pos, t, payload=None, critical=False, priority=None):
        """kind photo|video. Returns the EvidenceItem (its sha256 should be logged to the DAG by the caller)."""
        self.seq += 1
        eid = f"EV-{self.drone_id}-{self.seq}"
        data = payload if payload is not None else sim_payload(eid, kind)
        pr = priority if priority is not None else (PRIORITY['critical'] if critical else PRIORITY['normal'])
        it = EvidenceItem(eid, kind, reason, self.drone_id, round(t, 2), (round(pos[0], 1), round(pos[1], 1)), pr,
                          hashlib.sha256(data).hexdigest(), len(data), data)
        self.items.append(it)
        self._evict()
        return it

    def _evict(self):
        """Store full: drop (1) oldest NORMAL-priority VIDEO, (2) oldest normal photo; critical items are never dropped."""
        while self.used() > self.max_bytes:
            cands = [i for i in self.items if not i.done and i.priority != PRIORITY['critical']]
            if not cands:
                return
            cands.sort(key=lambda i: (0 if i.kind == 'video' else 1, i.t))
            self.items.remove(cands[0])
            self.evicted += 1

    def pending(self):
        return sorted((i for i in self.items if not i.done), key=lambda i: (i.priority, i.t))

    def flush(self, inbox, link_up, bw_bytes_per_s, dt):
        """Send up to bw*dt bytes. Thumbnails first (any priority order), then full payloads by priority. Resumable.
        Returns list of eids completed in this call."""
        if not link_up or bw_bytes_per_s <= 0:
            return []
        budget = int(bw_bytes_per_s * dt)
        finished = []
        for it in self.pending():                       # pass 1: thumbnails (operator sees every incident quickly)
            if budget <= 0:
                break
            if not it.thumb_sent:
                tb = min(SIM_SIZES['thumb'], it.size)
                inbox.receive_thumb(it, tb)
                it.thumb_sent, it.thumb_bytes = True, tb
                budget -= tb
        for it in self.pending():                       # pass 2: full payload, resume where it stopped
            if budget <= 0:
                break
            n = min(budget, it.size - it.sent)
            inbox.receive_chunk(it, it.sent, it.payload[it.sent:it.sent + n])
            it.sent += n
            budget -= n
            if it.sent >= it.size:
                if inbox.complete(it):
                    it.done = True
                    it.payload = b''                      # free on-drone storage once the operator verified it
                    finished.append(it.eid)
                else:
                    it.sent = 0                           # corrupted in transit -> resend from scratch
        return finished


class OperatorInbox:
    """Command-center side: reassembles chunks, verifies sha256 against what the drone committed, de-duplicates."""
    def __init__(self, committed=None):
        self.partial = {}                # eid -> bytearray
        self.thumbs = {}                 # eid -> (reason, drone, pos, t)
        self.complete_items = {}         # eid -> dict(meta, sha256)
        self.rejected = []
        self.committed = committed if committed is not None else {}   # eid -> sha256 from the signed ledger (optional cross-check)

    def receive_thumb(self, it, nbytes):
        self.thumbs.setdefault(it.eid, {'reason': it.reason, 'drone': it.drone_id, 'pos': it.pos, 't': it.t, 'kind': it.kind,
                                        'priority': it.priority})

    def receive_chunk(self, it, offset, data):
        buf = self.partial.setdefault(it.eid, bytearray())
        if offset == len(buf):
            buf.extend(data)
        elif offset < len(buf):                         # duplicate/resent chunk: overwrite
            buf[offset:offset + len(data)] = data
        else:                                           # gap: ask sender to restart
            self.partial[it.eid] = bytearray()

    def complete(self, it):
        if it.eid in self.complete_items:
            return True
        data = bytes(self.partial.get(it.eid, b''))
        sha = hashlib.sha256(data).hexdigest()
        expected = self.committed.get(it.eid, it.sha256)
        if len(data) != it.size or sha != expected:
            self.rejected.append((it.eid, 'hash-mismatch'))
            self.partial.pop(it.eid, None)
            return False
        self.complete_items[it.eid] = {'reason': it.reason, 'drone': it.drone_id, 'pos': it.pos, 't': it.t, 'kind': it.kind,
                                       'sha256': sha, 'size': len(data)}
        self.partial.pop(it.eid, None)
        return True
