"""OpenCV ArUco marker-pose estimation for advisory precision docking."""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class DockingPose:
    marker_id: int
    translation: tuple
    rotation: tuple


def _cv2_module(cv2_module=None):
    if cv2_module is not None:
        return cv2_module
    try:
        import cv2
    except ImportError as exc:
        raise RuntimeError('OpenCV with the aruco module is required for marker docking') from exc
    if not hasattr(cv2, 'aruco'):
        raise RuntimeError('installed OpenCV does not include cv2.aruco; install opencv-contrib-python')
    return cv2


def estimate_marker_pose(corners, marker_id, camera_matrix, distortion, marker_length_m,
                         cv2_module=None):
    """Estimate one square marker pose with solvePnP; returns camera-frame metres."""
    if marker_length_m <= 0:
        raise ValueError('marker_length_m must be positive')
    cv2 = _cv2_module(cv2_module)
    half = float(marker_length_m) / 2.0
    object_points = np.asarray([
        [-half, half, 0.0], [half, half, 0.0],
        [half, -half, 0.0], [-half, -half, 0.0],
    ], dtype=np.float32)
    image_points = np.asarray(corners, dtype=np.float32).reshape(4, 2)
    ok, rvec, tvec = cv2.solvePnP(
        object_points, image_points, np.asarray(camera_matrix, dtype=float),
        np.asarray(distortion, dtype=float),
    )
    if not ok:
        return None
    return DockingPose(
        int(marker_id),
        tuple(float(v) for v in np.asarray(tvec).reshape(3)),
        tuple(float(v) for v in np.asarray(rvec).reshape(3)),
    )


class ArucoLander:
    def __init__(self, camera_matrix, distortion, marker_length_m, dictionary_id=None,
                 cv2_module=None):
        self.cv2 = _cv2_module(cv2_module)
        aruco = self.cv2.aruco
        self.dictionary_id = dictionary_id if dictionary_id is not None else aruco.DICT_4X4_50
        self.dictionary = aruco.getPredefinedDictionary(self.dictionary_id)
        self.parameters = (aruco.DetectorParameters() if hasattr(aruco, 'DetectorParameters')
                           else aruco.DetectorParameters_create())
        self.camera_matrix = np.asarray(camera_matrix, dtype=float)
        self.distortion = np.asarray(distortion, dtype=float)
        self.marker_length_m = float(marker_length_m)

    def detect(self, frame):
        aruco = self.cv2.aruco
        if hasattr(aruco, 'ArucoDetector'):
            corners, ids, _ = aruco.ArucoDetector(self.dictionary, self.parameters).detectMarkers(frame)
        else:
            corners, ids, _ = aruco.detectMarkers(frame, self.dictionary, parameters=self.parameters)
        if ids is None:
            return ()
        results = []
        for points, marker_id in zip(corners, ids.reshape(-1)):
            pose = estimate_marker_pose(points, marker_id, self.camera_matrix, self.distortion,
                                        self.marker_length_m, self.cv2)
            if pose is not None:
                results.append(pose)
        return tuple(results)
