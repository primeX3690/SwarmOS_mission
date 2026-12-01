"""
hw/vision.py — onboard computer vision: YOLOv8 detection + optical-flow velocity (Jetson Orin Nano class)
==========================================================================================================
Pipeline on the drone (one process per drone, next to the flight stack):

    camera (CSI/USB, GStreamer)  --frames-->  Detector  --detections-->  sector custom AI (.swai / label_map)  -->  anomaly + evidence.capture()
                                  \\--gray-->  OpticalFlowOdometry --(vx,vz) m/s--> px4_nav_bridge.PX4NavBridge.on_velocity()  (GNSS-denied nav)

Detector backends (auto-picked, lazy imports; clear error if the package is missing):
    'tensorrt' : ultralytics YOLO('model.engine')   export on the Jetson:  yolo export model=yolov8n.pt format=engine half=True imgsz=640
    'onnx'     : onnxruntime (CUDA/TensorRT execution provider on Jetson, CPU elsewhere)
    'pt'       : ultralytics YOLO('model.pt')
    fallback   : MotionDetector (numpy frame differencing) so the pipeline + tests run with no model/GPU
Custom AI: fine-tune YOLOv8 on the customer's images (Hugging Face / own data), export, wrap with sign_model_file() -> the signed .swai
package decides WHERE it may run (custom_ai.resolve_host). `label_map` converts model classes to sector anomaly kinds.

OpticalFlowOdometry: ground velocity from image motion:   v = (d_px / f_px) * AGL / dt   (derotate with gyro when available).
OpenCV Lucas-Kanade (median flow, outlier-robust) if cv2 exists, else numpy FFT phase correlation. Needs a down-facing camera + height above ground.
Honest limits: textureless ground (water, snow, night without IR) -> `quality` drops, the caller must fall back to INS/UWB; scale depends on AGL accuracy.
"""
import math
from dataclasses import dataclass

import numpy as np


@dataclass
class Detection:
    label: str
    conf: float
    box: tuple          # x1, y1, x2, y2 pixels


class MotionDetector:
    """Dependency-free fallback detector: blocks that changed between frames."""
    def __init__(self, thresh=25, min_area=64, label='motion'):
        self.prev, self.thresh, self.min_area, self.label = None, thresh, min_area, label

    def detect(self, gray):
        g = np.asarray(gray, dtype=np.int16)
        out = []
        if self.prev is not None:
            m = np.abs(g - self.prev) > self.thresh
            if m.sum() >= self.min_area:
                ys, xs = np.nonzero(m)
                out.append(Detection(self.label, float(min(1.0, m.sum() / (m.size * 0.05))), (int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max()))))
        self.prev = g
        return out


class YoloDetector:
    def __init__(self, model_path, backend='auto', conf=0.35, imgsz=640, label_map=None, device=None):
        self.conf, self.imgsz, self.label_map, self.device = conf, imgsz, label_map or {}, device
        self.backend = self._pick(model_path) if backend == 'auto' else backend
        if self.backend in ('tensorrt', 'pt'):
            try:
                from ultralytics import YOLO
            except ImportError as e:
                raise RuntimeError("pip install ultralytics (YOLOv8); on Jetson use the JetPack-matched torch wheel") from e
            self.model = YOLO(model_path)
        elif self.backend == 'onnx':
            try:
                import onnxruntime as ort
            except ImportError as e:
                raise RuntimeError("pip install onnxruntime (or onnxruntime-gpu on Jetson)") from e
            prov = [p for p in ('TensorrtExecutionProvider', 'CUDAExecutionProvider', 'CPUExecutionProvider') if p in ort.get_available_providers()]
            self.sess = ort.InferenceSession(model_path, providers=prov)
        else:
            raise ValueError(self.backend)

    @staticmethod
    def _pick(path):
        p = str(path).lower()
        return 'tensorrt' if p.endswith('.engine') else 'onnx' if p.endswith('.onnx') else 'pt'

    def detect(self, frame_bgr):
        if self.backend == 'onnx':
            raise NotImplementedError("ONNX decode (NMS) is model-specific: export with `yolo export format=onnx nms=True` or use the ultralytics backends")
        res = self.model.predict(frame_bgr, conf=self.conf, imgsz=self.imgsz, verbose=False, device=self.device)[0]
        names = res.names
        out = []
        for b in res.boxes:
            raw = names[int(b.cls)]
            out.append(Detection(self.label_map.get(raw, raw), float(b.conf), tuple(float(x) for x in b.xyxy[0].tolist())))
        return out


def make_detector(model_path=None, **kw):
    """YOLO if a model is given and the runtime exists, else the dependency-free MotionDetector (logged by the caller)."""
    if model_path:
        try:
            return YoloDetector(model_path, **kw)
        except RuntimeError:
            pass
    return MotionDetector()


class OpticalFlowOdometry:
    def __init__(self, focal_px=600.0, use_cv2=True):
        self.f, self.prev = float(focal_px), None
        try:
            import cv2
            self.cv2 = cv2 if use_cv2 else None
        except ImportError:
            self.cv2 = None
        self.quality = 0.0

    def _shift_cv2(self, a, b):
        cv2 = self.cv2
        pts = cv2.goodFeaturesToTrack(a, maxCorners=200, qualityLevel=0.01, minDistance=7)
        if pts is None or len(pts) < 8:
            return None
        nxt, st, _ = cv2.calcOpticalFlowPyrLK(a, b, pts, None, winSize=(21, 21), maxLevel=3)
        ok = st.reshape(-1) == 1
        if ok.sum() < 8:
            return None
        d = (nxt.reshape(-1, 2) - pts.reshape(-1, 2))[ok]
        med = np.median(d, axis=0)
        inl = np.linalg.norm(d - med, axis=1) < 1.5
        self.quality = float(inl.mean() * min(1.0, ok.sum() / 60.0))
        return float(np.median(d[inl][:, 0])), float(np.median(d[inl][:, 1]))

    @staticmethod
    def _shift_fft(a, b):
        """Phase correlation with a Hann window; returns (dx, dy) such that b(x) = a(x - d). Sub-pixel by parabolic fit."""
        a = a.astype(np.float32); b = b.astype(np.float32)
        wy, wx = np.hanning(a.shape[0]), np.hanning(a.shape[1])
        win = np.outer(wy, wx).astype(np.float32)
        A, B = np.fft.fft2((a - a.mean()) * win), np.fft.fft2((b - b.mean()) * win)
        R = np.conj(A) * B
        R /= np.abs(R) + 1e-9
        r = np.fft.ifft2(R).real
        iy, ix = np.unravel_index(np.argmax(r), r.shape)
        peak, mean, std = r[iy, ix], r.mean(), r.std() + 1e-9

        def refine(i, n, line):
            l, c, h = line[(i - 1) % n], line[i], line[(i + 1) % n]
            d = (l - 2 * c + h)
            return 0.0 if abs(d) < 1e-12 else 0.5 * (l - h) / d
        dy = iy + refine(iy, r.shape[0], r[:, ix])
        dx = ix + refine(ix, r.shape[1], r[iy, :])
        if dy > r.shape[0] / 2: dy -= r.shape[0]
        if dx > r.shape[1] / 2: dx -= r.shape[1]
        return float(dx), float(dy), float(min(1.0, (peak - mean) / (6 * std)))

    def update(self, gray, dt, agl_m, yaw_rad=0.0, gyro_xy=(0.0, 0.0)):
        """gray: HxW uint8 (down-facing camera). Returns (vx_east, vz_north, quality) in the SIM frame, or None on the first frame.
        Image +x = body right, image +y = body backward (down-facing, nose-up); camera motion = -scene motion."""
        g = np.asarray(gray, dtype=np.uint8)
        if self.prev is None or dt <= 1e-6:
            self.prev = g
            return None
        if self.cv2 is not None:
            s = self._shift_cv2(self.prev, g)
            if s is None:
                self.quality = 0.0; self.prev = g
                return (0.0, 0.0, 0.0)
            dx, dy = s
        else:
            dx, dy, self.quality = self._shift_fft(self.prev, g)
        self.prev = g
        dx -= self.f * gyro_xy[0] * dt                      # derotate (small-angle): rad/s * f * dt pixels
        dy -= self.f * gyro_xy[1] * dt
        vb_right = -(dx / self.f) * agl_m / dt              # scene moves left when the drone moves right
        vb_fwd = (dy / self.f) * agl_m / dt                 # scene moves toward image +y (back) when the drone moves forward
        c, s_ = math.cos(yaw_rad), math.sin(yaw_rad)        # yaw 0 = facing North (+z); positive yaw turns toward East (+x)
        vx_e = vb_right * c + vb_fwd * s_
        vz_n = -vb_right * s_ + vb_fwd * c
        return vx_e, vz_n, self.quality


def frame_to_payload(frame, quality=85):
    """Evidence payload bytes: JPEG via cv2 if available, else raw .npy bytes (evidence.capture(payload=...))."""
    try:
        import cv2
        ok, buf = cv2.imencode('.jpg', frame, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
        if ok:
            return buf.tobytes()
    except ImportError:
        pass
    import io
    bio = io.BytesIO(); np.save(bio, np.asarray(frame)); return bio.getvalue()
