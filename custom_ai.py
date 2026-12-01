"""
custom_ai.py — Where custom AI lives & how it plugs in  (brief point G)
=======================================================================
Tumhare sawaal ka jawab: "har type ke drone ka custom AI aakhir KAHAN hoga, KAISE?"

  Sellable unit = swarmos-core (+ civilian/defence plugin) + SIGNED MODEL PACKAGE (.swai) jo customer ke data pe train hota hai.

  Model package = manifest + weights blob + vendor Ed25519 signature. Drone par load hone se pehle 4 check:
     1. signature (vendor key tumhare keyring mein)   2. weights sha256 manifest se match
     3. license (customer id + expiry)                4. hardware tier fit (RAM / compute) -> host decide
  Package mein ARBITRARY CODE nahi hota (security): weights sirf *data* hain; unhe chalane wale `Runner` classes core/plugin
  mein pehle se registered hain (threshold, linear/logistic; naye runner types signed plugin update se aate hain).

  HOSTING (HostResolver):
     nano / tiny drones      -> onboard sirf 'threshold' / tiny linear models; baaki gateway ya mesh-peer par
     small (Jetson-Nano/RPi) -> onboard small CNN/linear (runner ke hisaab se)
     medium/heavy (Orin class)-> onboard full model
     gateway drone / ground  -> heavy model; mesh ke through frames/feature vectors bhejte hain (agar link ho)
     cloud (sirf online)     -> training / retraining, big offline analytics — mission-critical inference kabhi cloud pe nahi
  Link cut hone par: onboard model chalta rehta hai; gateway/cloud-hosted model ke liye fallback = default distance-trigger detector.

  TRAINING DATA: DataRecorder mission frames (features + label + pose) jsonl mein save karta hai — baad mein customer-specific
  training (customer ke apne sector ka data) usi se hoti hai. Training code yahan nahi hai (tumne baad mein banane ko kaha).
"""
import hashlib
import json
import math
import time
from dataclasses import dataclass, field, asdict

from crypto_identity import DroneIdentity, verify_signature

TIERS = {                      # tier -> (RAM MB, compute MFLOPs per inference budget)
    'nano': (8, 5),
    'small': (512, 400),
    'medium': (4096, 6000),
    'heavy': (16384, 30000),
    'gateway': (16384, 30000),
}
FRAME_TIER = {'nano': 'nano', 'small_quad': 'small', 'vtol_wing': 'small', 'medium_hex': 'medium', 'heavy_lift': 'heavy'}


@dataclass
class ModelManifest:
    model_id: str
    version: str
    vendor: str
    customer: str
    use_case: str                 # e.g. 'mining'
    runner: str                   # 'threshold' | 'linear' | 'yolo'  (registered runner type; new types = signed core update)
    ram_mb: float
    mflops: float
    inputs: list
    outputs: list
    expires: float = 0.0          # unix time, 0 = never
    weights_sha256: str = ''


class AIPackage:
    def __init__(self, manifest, weights, signature=b''):
        self.manifest, self.weights, self.signature = manifest, weights, signature

    def _payload(self):
        return json.dumps(asdict(self.manifest), sort_keys=True).encode()

    @classmethod
    def create(cls, manifest, weights_obj, vendor_identity):
        # weights_obj: JSON-able data (threshold/linear runners)  OR  raw bytes (binary runners, e.g. a YOLOv8 .pt/.engine/.onnx file)
        blob = bytes(weights_obj) if isinstance(weights_obj, (bytes, bytearray)) else json.dumps(weights_obj, sort_keys=True).encode()
        manifest.weights_sha256 = hashlib.sha256(blob).hexdigest()
        pkg = cls(manifest, blob)
        pkg.signature = vendor_identity.sign(pkg._payload())
        return pkg


class Keyring:
    """Trusted vendor public keys (tumhari company key) — drone par pre-provisioned."""
    def __init__(self):
        self.vendors = {}

    def trust(self, vendor, public_key):
        self.vendors[vendor] = public_key


class LoadError(Exception):
    pass


# --- runners (data-only models) -------------------------------------------------------
class ThresholdRunner:
    """weights: {'feature': 'gas_ppm', 'above': 50.0}  -> detects when feature crosses a threshold."""
    def __init__(self, w):
        self.w = w

    def __call__(self, feats):
        v = feats.get(self.w['feature'], 0.0)
        return {'detect': v > self.w['above'], 'score': v / max(self.w['above'], 1e-9)}


class LinearRunner:
    """weights: {'bias': b, 'coef': {'f1': c1,...}, 'threshold': 0.5} -> logistic regression."""
    def __init__(self, w):
        self.w = w

    def __call__(self, feats):
        z = self.w.get('bias', 0.0) + sum(c * feats.get(k, 0.0) for k, c in self.w['coef'].items())
        p = 1.0 / (1.0 + math.exp(-z))
        return {'detect': p >= self.w.get('threshold', 0.5), 'score': p}


YOLO_FACTORY = None      # tests / custom stacks: callable(model_path) -> detector with .detect(frame) (default: hw.vision.YoloDetector)


class YoloRunner:
    """BINARY runner for a fine-tuned YOLOv8 model (Hugging Face / customer-trained). The weights blob is the raw model file; it is
    hash+signature verified by AIRuntime.load BEFORE it is written to the model cache and opened. The package still carries no
    executable code: the code that runs it is hw/vision.py in core. feats = {'frame': ndarray}; manifest.outputs = class names that
    count as an anomaly for this sector."""
    binary = True

    def __init__(self, blob, manifest=None, cache_dir=None):
        import os, tempfile
        sha = hashlib.sha256(blob).hexdigest()[:16]
        ext = '.engine' if blob[:4] != b'PK\x03\x04' and manifest and manifest.model_id.endswith('.engine') else '.pt'
        if manifest and manifest.model_id.endswith('.onnx'):
            ext = '.onnx'
        d = cache_dir or os.path.join(tempfile.gettempdir(), 'swarmos_models')
        os.makedirs(d, exist_ok=True)
        path = os.path.join(d, f"{sha}{ext}")
        if not os.path.exists(path):
            with open(path, 'wb') as f:
                f.write(blob)
        self.classes = set(manifest.outputs) if manifest and manifest.outputs else None
        try:
            if YOLO_FACTORY is not None:
                self.det = YOLO_FACTORY(path)
            else:
                from hw.vision import YoloDetector
                self.det = YoloDetector(path)
        except RuntimeError as e:
            raise LoadError(f"YOLO runtime unavailable: {e}")

    def __call__(self, feats):
        dets = self.det.detect(feats['frame'])
        if self.classes is not None:
            dets = [d for d in dets if d.label in self.classes]
        best = max((d.conf for d in dets), default=0.0)
        return {'detect': bool(dets), 'score': best, 'detections': dets}


class CnnRunner:
    """BINARY runner for a small convolutional net (hw/cnn.py, pure numpy -> runs on any drone CPU). The blob is an np.savez of ARRAYS
    (loaded with allow_pickle=False): data only, no code. feats = {'frame': HxW patch or NxHxW stack}; detects when P(class 1) >= threshold."""
    binary = True

    def __init__(self, blob, manifest=None, cache_dir=None, threshold=0.5):
        from hw.cnn import TinyCNN
        try:
            self.net = TinyCNN.from_blob(blob)
        except Exception as e:
            raise LoadError(f"CNN weights unreadable: {e}")
        self.thr = threshold

    def __call__(self, feats):
        p = self.net.forward(feats['frame'])[:, 1]
        return {'detect': bool((p >= self.thr).any()), 'score': float(p.max()), 'probs': p.tolist()}


RUNNERS = {'threshold': ThresholdRunner, 'linear': LinearRunner, 'yolo': YoloRunner, 'cnn': CnnRunner}


def sign_model_file(weights_path, manifest, vendor_identity):
    """Wrap a model file (YOLOv8 .pt/.onnx/.engine or a CNN .npz) into a signed AIPackage (manifest + sha256 + Ed25519)."""
    with open(weights_path, 'rb') as f:
        return AIPackage.create(manifest, f.read(), vendor_identity)


def package_to_json(pkg):
    import base64
    sig = pkg.signature.hex() if isinstance(pkg.signature, (bytes, bytearray)) else pkg.signature
    return json.dumps({'manifest': asdict(pkg.manifest), 'weights_b64': base64.b64encode(pkg.weights).decode(), 'signature': sig,
                       'sig_hex': isinstance(pkg.signature, (bytes, bytearray))}, indent=1)


def package_from_json(text):
    import base64
    d = json.loads(text)
    sig = bytes.fromhex(d['signature']) if d.get('sig_hex') else d['signature']
    return AIPackage(ModelManifest(**d['manifest']), base64.b64decode(d['weights_b64']), sig)


def resolve_host(manifest, frame, gateway_reachable=False, online=False):
    """-> (where, reason). where in 'onboard' | 'gateway' | 'cloud-analytics' | 'reject'."""
    tier = FRAME_TIER.get(frame, 'small')
    ram, fl = TIERS[tier]
    if manifest.ram_mb <= ram and manifest.mflops <= fl:
        return 'onboard', f"fits {tier} tier ({manifest.ram_mb} MB <= {ram} MB, {manifest.mflops} MFLOPs <= {fl})"
    gram, gfl = TIERS['gateway']
    if gateway_reachable and manifest.ram_mb <= gram and manifest.mflops <= gfl:
        return 'gateway', f"too big for {tier}; hosted on gateway drone, feature vectors over mesh (needs link)"
    if online:
        return 'cloud-analytics', "too big for fleet; offline analytics only, NOT real-time inference"
    return 'reject', f"does not fit {tier} tier and no gateway/online path"


class AIRuntime:
    def __init__(self, drone_id, frame, keyring, customer, now=time.time):
        self.drone_id, self.frame, self.keyring, self.customer, self.now = drone_id, frame, keyring, customer, now
        self.models = {}
        self.where = {}

    def load(self, pkg, gateway_reachable=False, online=False):
        m = pkg.manifest
        pub = self.keyring.vendors.get(m.vendor)
        if pub is None:
            raise LoadError(f"vendor {m.vendor!r} not trusted")
        if not verify_signature(pub, pkg._payload(), pkg.signature):
            raise LoadError("bad manifest signature")
        if hashlib.sha256(pkg.weights).hexdigest() != m.weights_sha256:
            raise LoadError("weights hash mismatch (tampered)")
        if m.customer != self.customer:
            raise LoadError(f"license is for customer {m.customer!r}, not {self.customer!r}")
        if m.expires and self.now() > m.expires:
            raise LoadError("license expired")
        if m.runner not in RUNNERS:
            raise LoadError(f"unknown runner {m.runner!r} (needs signed plugin update)")
        import profiles                                       # sector lock: a build sold for sector X refuses a model for sector Y
        allowed = profiles.allowed_sectors()
        if allowed is not None and m.use_case not in allowed:
            raise LoadError(f"model use_case {m.use_case!r} is outside this build's sector(s) {list(allowed)}")
        where, why = resolve_host(m, self.frame, gateway_reachable, online)
        if where == 'reject':
            raise LoadError(why)
        self.where[m.model_id] = (where, why)
        runner_cls = RUNNERS[m.runner]
        runner = runner_cls(pkg.weights, m) if getattr(runner_cls, 'binary', False) else runner_cls(json.loads(pkg.weights))
        self.models[m.model_id] = (runner, where)
        return where, why

    def infer(self, model_id, feats, fallback=None):
        """Onboard => runs. gateway-hosted but link cut => fallback (default trigger logic)."""
        runner, where = self.models[model_id]
        if where != 'onboard' and fallback is not None:
            return fallback(feats)
        return runner(feats)


def as_detector(runtime, model_id, feature_fn, fallback_range=None):
    """Engine hook: engine.detector = as_detector(...). feature_fn(agent, anomaly) -> feature dict (sensor reading)."""
    def detect(agent, anomaly):
        res = runtime.infer(model_id, feature_fn(agent, anomaly), fallback=lambda f: {'detect': True})
        return bool(res['detect'])
    return detect


class DataRecorder:
    """Flight frames -> jsonl for later customer-specific training (mining etc.)."""
    def __init__(self, path):
        self.f = open(path, 'a')

    def record(self, t, drone_id, pose, features, label=None):
        self.f.write(json.dumps({'t': round(t, 2), 'drone': drone_id, 'pose': pose, 'features': features, 'label': label}) + '\n')

    def close(self):
        self.f.close()
