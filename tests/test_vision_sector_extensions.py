import os
import sys
from types import SimpleNamespace

import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, ROOT)

from ops.sector_algorithms import multi_angle_plan, voronoi_cells
from vision.aruco_lander import estimate_marker_pose
from vision.edge_detector import EdgeDetector
from hw.vision import Detection


def _area(polygon):
    return abs(sum(
        polygon[i][0] * polygon[(i + 1) % len(polygon)][1] -
        polygon[(i + 1) % len(polygon)][0] * polygon[i][1]
        for i in range(len(polygon))
    ) / 2.0) if polygon else 0.0


def test_voronoi_cells_partition_area_without_overlapping_interiors():
    cells = voronoi_cells(((-2, 0), (2, 0)), (-4, -3, 4, 3))
    assert len(cells) == 2
    assert abs(sum(_area(cell) for cell in cells) - 48.0) < 1e-8
    assert all(cell for cell in cells)


def test_multi_angle_plan_has_distinct_views_around_asset():
    points = multi_angle_plan((1, 2), 5, angles=4)
    assert len(set(points)) == 4
    assert all(abs(((x - 1) ** 2 + (z - 2) ** 2) ** 0.5 - 5) < 1e-8 for x, z in points)


def test_edge_detector_headless_fallback_filters_by_sector_and_projects():
    detector = EdgeDetector(sector='rescue')
    detections = detector.detect(simulated=(
        Detection('survivor', 0.9, (40, 40, 60, 60)),
        Detection('crop', 0.8, (10, 10, 20, 20)),
    ))
    assert [d.label for d in detections] == ['survivor']
    projected = detector.project_to_world(
        detections[0], np.array([[100, 0, 50], [0, 100, 50], [0, 0, 1]]),
        (1, 10, 2), altitude_m=10,
    )
    assert projected.world_position == (1.0, 0.0, 2.0)


def test_aruco_pose_uses_solvepnp_without_importing_opencv():
    class FakeCv2:
        @staticmethod
        def solvePnP(object_points, image_points, camera_matrix, distortion):
            assert object_points.shape == (4, 3)
            assert image_points.shape == (4, 2)
            return True, np.array([[0.1], [0.2], [0.3]]), np.array([[1.0], [2.0], [3.0]])

    pose = estimate_marker_pose(
        [[[0, 0], [1, 0], [1, 1], [0, 1]]], 7,
        np.eye(3), np.zeros(5), 0.2, cv2_module=FakeCv2,
    )
    assert pose.marker_id == 7 and pose.translation == (1.0, 2.0, 3.0)


def test_sector_detection_filter_requires_known_labels():
    from plugins.civilian.sectors import detections_for_sector
    result = detections_for_sector('railway', (
        Detection('crack', 0.9, (0, 0, 5, 5)),
        Detection('person', 0.8, (1, 1, 4, 4)),
    ))
    assert [item.label for item in result] == ['crack']
