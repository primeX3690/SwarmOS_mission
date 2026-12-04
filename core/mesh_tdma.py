"""Authenticated join/leave coordination and deterministic millisecond TDMA."""

import hashlib
import hmac
import json
import math
import secrets

from config import HOP_KEY
from crypto_identity import verify_signature


_KIND_OFFSET = {'VIO': 0, 'BATTERY': 1, 'DAG': 2}


class MeshTDMAScheduler:
    """Simulation-friendly coordinator; radio I/O remains the caller's responsibility."""

    def __init__(self, slot_ms=10, frame_ms=3000, max_nodes=100, group_key=HOP_KEY,
                 trusted_keys=None):
        if slot_ms <= 0 or frame_ms <= 0 or frame_ms % slot_ms:
            raise ValueError('frame_ms must be a positive multiple of slot_ms')
        self.slot_ms = int(slot_ms)
        self.frame_ms = int(frame_ms)
        self.max_nodes = min(int(max_nodes), frame_ms // (slot_ms * len(_KIND_OFFSET)))
        if self.max_nodes < 1:
            raise ValueError('scheduler must have at least one slot')
        self.group_key = bytes(group_key)
        if not self.group_key:
            raise ValueError('group_key must not be empty')
        self.trusted_keys = {str(k): bytes(v) for k, v in (trusted_keys or {}).items()}
        self.members = set()
        self.pending = {}

    @staticmethod
    def _payload(purpose, node_id, nonce):
        return json.dumps([purpose, str(node_id), nonce.hex()], separators=(',', ':')).encode()

    def begin_join(self, node_id):
        node_id = str(node_id)
        if node_id in self.members:
            return {'node_id': node_id, 'state': 'joined'}
        if len(self.members) >= self.max_nodes:
            raise RuntimeError('TDMA member capacity reached')
        nonce = secrets.token_bytes(16)
        mode = 'ed25519' if node_id in self.trusted_keys else 'hmac'
        challenge = {
            'node_id': node_id,
            'nonce': nonce,
            'mode': mode,
            'auth': hmac.new(self.group_key, self._payload('join', node_id, nonce),
                             hashlib.sha256).digest(),
        }
        self.pending[node_id] = challenge
        return dict(challenge)

    def make_join_proof(self, challenge, identity=None):
        """Create a response at the joining node using its identity or provisioned group key."""
        node_id, nonce = str(challenge['node_id']), challenge['nonce']
        payload = self._payload('proof', node_id, nonce)
        if challenge['mode'] == 'ed25519':
            if identity is None or str(identity.drone_id) != node_id:
                raise ValueError('matching Ed25519 identity is required')
            return identity.sign(payload)
        return hmac.new(self.group_key, payload, hashlib.sha256).digest()

    def complete_join(self, node_id, proof):
        node_id = str(node_id)
        challenge = self.pending.get(node_id)
        if challenge is None:
            return False
        auth_ok = hmac.compare_digest(
            challenge['auth'],
            hmac.new(self.group_key, self._payload('join', node_id, challenge['nonce']),
                     hashlib.sha256).digest(),
        )
        payload = self._payload('proof', node_id, challenge['nonce'])
        if challenge['mode'] == 'ed25519':
            proof_ok = verify_signature(self.trusted_keys[node_id], payload, proof)
        else:
            expected = hmac.new(self.group_key, payload, hashlib.sha256).digest()
            proof_ok = hmac.compare_digest(expected, proof)
        self.pending.pop(node_id, None)
        if not auth_ok or not proof_ok or len(self.members) >= self.max_nodes:
            return False
        self.members.add(node_id)
        return True

    def leave_token(self, node_id):
        node_id = str(node_id)
        return hmac.new(self.group_key, self._payload('leave', node_id, b''), hashlib.sha256).digest()

    def leave(self, node_id, token):
        node_id = str(node_id)
        expected = self.leave_token(node_id)
        if node_id not in self.members or not hmac.compare_digest(expected, token):
            return False
        self.members.remove(node_id)
        self.pending.pop(node_id, None)
        return True

    def slot_for(self, node_id):
        """Stable slot assignment for the current membership set, independent of join order."""
        node_id = str(node_id)
        if node_id not in self.members:
            raise KeyError(f'node {node_id!r} is not joined')
        groups = self.frame_ms // (self.slot_ms * len(_KIND_OFFSET))
        if len(self.members) > groups:
            raise RuntimeError('TDMA frame has insufficient slots')
        assigned = {}
        for member in sorted(self.members):
            start = int.from_bytes(hashlib.sha256(member.encode()).digest()[:8], 'big') % groups
            for offset in range(groups):
                group = (start + offset) % groups
                if group not in assigned:
                    assigned[group] = member
                    break
        group = next(slot for slot, member in assigned.items() if member == node_id)
        return group * len(_KIND_OFFSET)

    def transmission_window(self, node_id, now_ms, kind='VIO', interval_ms=0.0):
        if kind not in _KIND_OFFSET:
            raise ValueError(f'unsupported TDMA packet kind {kind!r}')
        slot = self.slot_for(node_id) + _KIND_OFFSET[kind]
        interval_ms = max(0.0, float(interval_ms))
        end = float(now_ms)
        if interval_ms >= self.frame_ms:
            offset = end % self.frame_ms
            start = slot * self.slot_ms
            return start <= offset < start + self.slot_ms
        begin = end - interval_ms
        start = slot * self.slot_ms
        first_frame = math.floor(begin / self.frame_ms) - 1
        last_frame = math.floor(end / self.frame_ms) + 1
        return any(frame * self.frame_ms + start < end and
                   frame * self.frame_ms + start + self.slot_ms > begin
                   for frame in range(first_frame, last_frame + 1))

    def packet_slot(self, node_id, kind, payload, now_ms, interval_ms=0.0):
        """Return metadata for a supported state packet; caller transmits in the assigned slot."""
        if kind not in _KIND_OFFSET:
            raise ValueError(f'unsupported TDMA packet kind {kind!r}')
        slot = self.slot_for(node_id) + _KIND_OFFSET[kind]
        return {
            'node_id': str(node_id),
            'kind': kind,
            'payload': payload,
            'slot': slot,
            'slot_ms': self.slot_ms,
            'frame_ms': self.frame_ms,
            'transmit_now': self.transmission_window(node_id, now_ms, kind, interval_ms),
        }
