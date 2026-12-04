"""Sector-selected YOLO/OpenCV detection with a headless simulation fallback."""

import json
import math
import os
import warnings
from dataclasses import dataclass
from datetime import datetime, timezone

import numpy as np

from hw.vision import Detection, MotionDetector, make_detector
from ops.sector_algorithms import filter_sector_detections


@dataclass(frozen=True)
class WorldDetection:
    detection: Detection
    world_position: tuple


def _read_manifest(path):
    with open(path, encoding='utf-8') as stream:
        manifest = json.load(stream)
    if not isinstance(manifest, dict):
        raise ValueError('swarm manifest must be a JSON object')
    return manifest


def _active_manifest(manifest_path=None):
    candidate = manifest_path or os.environ.get('SWARMOS_MANIFEST')
    if candidate is None:
        candidate = os.path.join(os.path.dirname(__file__), '..', 'swarm_manifest.json')
    candidate = os.path.abspath(candidate)
    return (candidate, _read_manifest(candidate)) if os.path.isfile(candidate) else (None, None)


def resolve_model_slot(sector='agri', plugin_id=None, manifest_path=None):
    """Resolve the selected plugin's local best.pt, respecting the baked build profile."""
    manifest_file, manifest = _active_manifest(manifest_path)
    if manifest is not None:
        requested = str(manifest.get('plugin_id', ''))
        if plugin_id and requested and plugin_id != requested:
            raise ValueError(f"plugin {plugin_id!r} does not match active manifest {requested!r}")
        model = manifest.get('model_path')
        if not model:
            return sector or manifest.get('sector', 'agri'), manifest.get('ai_slot'), None, manifest.get('plugin_id')
        root = os.path.dirname(manifest_file)
        path = os.path.realpath(os.path.join(root, model))
        if os.path.commonpath((root, path)) != os.path.realpath(root):
            raise ValueError('manifest model_path must stay inside the package')
        return manifest.get('sector', sector or 'agri'), manifest.get('ai_slot'), path, manifest.get('plugin_id')

    import plugins

    specs = plugins.discover()
    normalized_sector = str(sector or '').strip().lower()
    candidates = [
        spec for spec in specs.values()
        if normalized_sector in (
            spec.sector.lower(),
            spec.id.rsplit('.', 1)[-1].lower(),
            spec.ai_slot.lower(),
        )
    ]
    if plugin_id:
        candidates = [spec for spec in candidates if spec.id == plugin_id]
        if not candidates:
            raise ValueError(f"plugin {plugin_id!r} is not available for sector {sector!r}")
    if not candidates:
        return sector or 'agri', None, None, None
    spec = sorted(candidates, key=lambda item: item.id)[0]
    return spec.sector, spec.ai_slot, spec.ai_model_path, spec.id


class EdgeDetector:
    def __init__(self, model_path=None, sector='agri', plugin_id=None, manifest_path=None,
                 store_forward=None, drone_id=None, **detector_options):
        active_sector, self.ai_slot, slot_path, self.plugin_id = resolve_model_slot(
            sector=sector, plugin_id=plugin_id, manifest_path=manifest_path,
        )
        self.sector = active_sector or sector
        self.store_forward, self.drone_id = store_forward, drone_id
        selected_path = model_path or slot_path
        if selected_path and (not os.path.isfile(selected_path) or os.path.getsize(selected_path) == 0):
            warnings.warn(f'AI model slot is empty or missing: {selected_path}; using headless fallback',
                          RuntimeWarning)
            selected_path = None
        self.detector = make_detector(selected_path, **detector_options)
        self.headless = isinstance(self.detector, MotionDetector)
        if selected_path and self.headless:
            warnings.warn('YOLO runtime/model unavailable; using motion fallback', RuntimeWarning)
        if self.store_forward is not None and not self.drone_id:
            raise ValueError('drone_id is required when store_forward is enabled')

    def _record(self, detections):
        if self.store_forward is None:
            return
        now = datetime.now(timezone.utc).isoformat()
        for detection in detections:
            self.store_forward.record_detection({
                'drone_id': str(self.drone_id),
                'sector': self.sector,
                'plugin_id': self.plugin_id,
                'ai_slot': self.ai_slot,
                'timestamp': now,
                'label': detection.label,
                'confidence': float(detection.conf),
                'bbox': [float(value) for value in detection.box],
            })

    def detect(self, frame_bgr=None, simulated=()):
        """Return detections for a frame, or supplied synthetic detections without a camera."""
        if frame_bgr is None:
            found = filter_sector_detections(self.sector, simulated, self.plugin_id)
        else:
            frame = np.asarray(frame_bgr)
            if frame.size == 0:
                raise ValueError('camera frame must not be empty')
            if self.headless:
                gray = frame if frame.ndim == 2 else np.mean(frame[..., :3], axis=2).astype(np.uint8)
                found = self.detector.detect(gray)
            else:
                found = self.detector.detect(frame)
            found = filter_sector_detections(self.sector, found, self.plugin_id)
        self._record(found)
        return found

    @staticmethod
    def project_to_world(detection, camera_matrix, camera_position, altitude_m, yaw_rad=0.0):
        """Project the bounding-box centre from a nadir camera into local XYZ coordinates."""
        matrix = np.asarray(camera_matrix, dtype=float)
        if matrix.shape != (3, 3) or altitude_m <= 0:
            raise ValueError('camera_matrix must be 3x3 and altitude_m must be positive')
        x1, y1, x2, y2 = detection.box
        u, v = (x1 + x2) / 2.0, (y1 + y2) / 2.0
        right = (u - matrix[0, 2]) * altitude_m / matrix[0, 0]
        forward = -(v - matrix[1, 2]) * altitude_m / matrix[1, 1]
        c, s = math.cos(yaw_rad), math.sin(yaw_rad)
        east, north = right * c + forward * s, -right * s + forward * c
        px, py, pz = map(float, camera_position)
        return WorldDetection(detection, (px + east, py - altitude_m, pz + north))
