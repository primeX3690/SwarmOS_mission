"""
crypto_identity.py — per-drone Ed25519 identities + mission trust anchor
=========================================================================
BUGFIX (design gap): DAG hash unkeyed tha — koi bhi sahi SHA-256 ke saath fake event bana
sakta tha. Ab har drone ke paas apna Ed25519 keypair hai aur DAG node uske signature ke
bina accept nahi hota.

Trust model (real deployments jaisa):
  MissionAuthority   — operator ki pre-mission offline key. Har drone ki public key ka
                       certificate (authority signature) issue karta hai (enroll()).
  TrustStore         — har drone mein authority ki *public* key pehle se hoti hai (trust
                       anchor). Peer ki public key tabhi maani jaati hai jab uska certificate
                       authority-signature se verify ho.
  DroneIdentity      — drone ki private key (drone ke bahar kabhi nahi jaati) + sign().

Simulation note: `get_default_authority()` ek process-wide authority deta hai taaki
`ConsensusDAGLedger(owner_id=...)` bina extra wiring ke signed ho. Verification results
cache hote hain (pure function) — sirf simulation speed ke liye.
"""
import functools
import os

try:
    from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey, Ed25519PublicKey
    from cryptography.hazmat.primitives import serialization
    from cryptography.exceptions import InvalidSignature
    BACKEND = "cryptography"
except ImportError:                                   # pragma: no cover
    import ed25519_ref
    BACKEND = "pure-python"


def _raw_public(sk_bytes):
    if BACKEND == "cryptography":
        sk = Ed25519PrivateKey.from_private_bytes(sk_bytes)
        return sk.public_key().public_bytes(serialization.Encoding.Raw, serialization.PublicFormat.Raw)
    return ed25519_ref.public_key(sk_bytes)


def _sign(sk_bytes, msg):
    if BACKEND == "cryptography":
        return Ed25519PrivateKey.from_private_bytes(sk_bytes).sign(msg)
    return ed25519_ref.sign(sk_bytes, msg)


@functools.lru_cache(maxsize=200_000)
def verify_signature(public_key, msg, signature):
    """True sirf tab jab `signature`, `public_key` ke private-key ne `msg` pe banayi ho."""
    try:
        if BACKEND == "cryptography":
            Ed25519PublicKey.from_public_bytes(public_key).verify(signature, msg)
            return True
        return ed25519_ref.verify(public_key, msg, signature)
    except Exception:
        return False


class DroneIdentity:
    def __init__(self, drone_id, secret=None):
        self.drone_id = str(drone_id)
        self._secret = secret if secret is not None else os.urandom(32)
        self.public_key = _raw_public(self._secret)

    def sign(self, msg):
        return _sign(self._secret, msg)


def _cert_payload(drone_id, public_key):
    return b"SWARMOS-CERT|" + str(drone_id).encode() + b"|" + public_key


class TrustStore:
    """Authority public key (trust anchor) + abhi tak verify ho chuke drone certificates."""
    def __init__(self, authority_public_key):
        self.authority_public_key = authority_public_key
        self._keys = {}

    def register(self, drone_id, public_key, certificate):
        if not verify_signature(self.authority_public_key, _cert_payload(drone_id, public_key), certificate):
            return False
        self._keys[str(drone_id)] = public_key
        return True

    def public_key(self, drone_id):
        return self._keys.get(str(drone_id))


class MissionAuthority:
    def __init__(self):
        self._identity = DroneIdentity("MISSION-AUTHORITY")
        self.trust = TrustStore(self._identity.public_key)
        self._identities = {}
        self._certs = {}

    def enroll(self, drone_id):
        """Drone ko identity + certificate do (pre-mission, operator ke paas). Idempotent."""
        key = str(drone_id)
        if key not in self._identities:
            ident = DroneIdentity(key)
            cert = self._identity.sign(_cert_payload(key, ident.public_key))
            assert self.trust.register(key, ident.public_key, cert)
            self._identities[key] = ident
            self._certs[key] = cert
        return self._identities[key]


    def certificate(self, drone_id):
        """Authority-signed certificate of an enrolled drone (sent in UDP-mesh HELLO so peers can verify its key offline)."""
        return self._certs[str(drone_id)]


_default_authority = None


def get_default_authority():
    global _default_authority
    if _default_authority is None:
        _default_authority = MissionAuthority()
    return _default_authority


def reset_default_authority():
    """Tests/new mission ke liye fresh authority."""
    global _default_authority
    _default_authority = None
