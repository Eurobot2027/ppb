"""Metric floor routes from a rendered, tilted, calibrated camera view."""
import json
import math
from pathlib import Path
import subprocess
import sys

import cv2
import numpy as np
import pytest

from camera.floor_planning import plan_floor_route, robot_radius, to_floor
from camera.pi_path import annotate_floor_route
from camera.pi_vision import Detector

ROOT = Path(__file__).resolve().parents[1]
K = np.array([[600.0, 0, 320], [0, 600, 240], [0, 0, 1]])
D = np.zeros(5)
MARKER_M = 0.095
# Floor-frame marker centers (x, y, height); 5 is the floor reference at the origin.
LAYOUT = {5: (0.0, 0.0, 0.0), 1: (-0.25, 0.05, 0.15), 2: (0.25, 0.35, 0.0), 3: (0.0, 0.2, 0.0)}


def camera_pose(position=(0.0, -0.45, 0.85), target=(0.0, 0.25, 0.0)):
    z = np.subtract(target, position)
    z /= np.linalg.norm(z)
    x = np.cross(z, (0, 0, 1))
    x /= np.linalg.norm(x)
    rotation = np.stack([x, np.cross(z, x), z])  # Optical frame: x right, y down, z forward.
    return cv2.Rodrigues(rotation)[0], -rotation @ np.asarray(position)


def render(layout=LAYOUT):
    """Draw flat markers, aligned with the floor axes, as a tilted camera sees them."""
    rvec, tvec = camera_pose()
    canvas = np.full((480, 640), 255, np.uint8)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    generate = getattr(cv2.aruco, "generateImageMarker", None) or cv2.aruco.drawMarker
    size = 200
    half = MARKER_M / 2
    for marker_id, (x, y, h) in layout.items():
        corners = np.array([[x - half, y + half, h], [x + half, y + half, h],
                            [x + half, y - half, h], [x - half, y - half, h]])
        pixels = cv2.projectPoints(corners, rvec, tvec, K, D)[0].reshape(4, 2)
        homography = cv2.getPerspectiveTransform(
            np.float32([[0, 0], [size, 0], [size, size], [0, size]]), np.float32(pixels))
        marker = cv2.warpPerspective(generate(dictionary, marker_id, size), homography,
                                     (640, 480), flags=cv2.INTER_LINEAR, borderValue=255)
        mask = cv2.warpPerspective(np.full((size, size), 255, np.uint8), homography, (640, 480))
        canvas[mask > 127] = marker[mask > 127]
    return cv2.cvtColor(canvas, cv2.COLOR_GRAY2BGR)


def calibrated_detector():
    return Detector("DICT_4X4_50", (K, D), MARKER_M)


def min_clearance(route, center):
    return min(math.dist(p, center) for a, b in zip(route, route[1:])
               for p in np.linspace(a, b, 100))


def test_tilted_view_recovers_floor_positions_height_and_detours():
    overlay, route, error, info = annotate_floor_route(
        render(), calibrated_detector(), 1, 2, 5, robot_radius_m=0.08, obstacle_size_m=MARKER_M)
    assert error is None
    assert info["heights"][1] == pytest.approx(0.15, abs=0.015)
    for marker_id in (1, 2, 3):
        assert info["positions"][marker_id] == pytest.approx(LAYOUT[marker_id][:2], abs=0.015)
    assert route[0] == pytest.approx(info["positions"][1])
    assert route[-1] == pytest.approx(info["positions"][2])
    # The obstacle lies on the straight line, so the route must bend around it.
    (obstacle,) = info["obstacles"]
    assert obstacle["inflated_m"] == pytest.approx(MARKER_M / math.sqrt(2) + 0.08)
    assert min_clearance(route, obstacle["center"]) >= obstacle["inflated_m"] - 0.01
    assert info["length_m"] > math.dist(LAYOUT[1][:2], LAYOUT[2][:2]) + 0.01
    assert not np.array_equal(overlay, render())


def test_robot_radius_encloses_the_footprint_plus_clearance():
    assert robot_radius(0.395, 0.25, 0.02) == pytest.approx(math.hypot(0.395, 0.25) / 2 + 0.02)


def flat(marker_id, x, y):
    # Reference pose rvec=0, tvec=(0,0,1): floor xy equals camera xy one metre away.
    return dict(id=marker_id, center_px=[0, 0], corners_px=[[0, 0]] * 4,
                pose=dict(rvec_rad=[0.0, 0.0, 0.0], tvec_m=[x, y, 1.0]))


def plan(detections, **kwargs):
    options = dict(robot_radius_m=0.05, obstacle_size_m=0.05) | kwargs
    return plan_floor_route(detections, 1, 2, 5, **options)


def test_floor_route_failures_are_explicit():
    scene = [flat(5, 0, 0), flat(1, 0, 0), flat(2, 0.5, 0)]
    route, error, info = plan(scene)
    assert error is None and route == [(0, 0), (0.5, 0)]
    assert to_floor(scene[0]["pose"], [[0.2, 0.1, 1.3]])[0] == pytest.approx([0.2, 0.1, 0.3])
    assert "Floor reference marker 5 not visible" in plan(scene[1:])[1]
    unposed = scene[:2] + [dict(scene[2], pose=None)]
    assert "Goal marker 2 has no metric pose" in plan(unposed)[1]
    assert "Duplicate" in plan(scene + [flat(1, 0.2, 0)])[1]
    assert "Robot is inside" in plan(scene + [flat(3, 0.05, 0)])[1]
    assert "Goal is inside" in plan(scene + [flat(3, 0.45, 0)])[1]
    wall = [flat(10 + i, 0.25, y) for i, y in enumerate(np.arange(-0.6, 0.61, 0.05))]
    # Zero margin keeps the planning area inside the wall's inflated ends.
    route, error, _ = plan(scene + wall, margin_m=0)
    assert route is None and "No obstacle-free" in error
    assert "too large" in plan(scene, cell_m=0.0001)[1]


def test_cli_floor_mode_streams_jpeg_and_validates_options(tmp_path):
    image_path, calibration = tmp_path / "floor.png", tmp_path / "calibration.json"
    assert cv2.imwrite(str(image_path), render())
    calibration.write_text(json.dumps(dict(schema_version=1, image_size=[640, 480],
                                           camera_matrix=K.tolist(), dist_coeffs=D.tolist())))
    base = [sys.executable, "-m", "camera.pi_path", "1", "2", "--image", str(image_path)]
    floor = ["--calibration", str(calibration), "--marker-length-m", str(MARKER_M)]
    robot = ["--robot-length-m", "0.1", "--robot-width-m", "0.1"]
    result = subprocess.run(base + floor + robot, cwd=ROOT, capture_output=True, check=True,
                            timeout=20)
    assert result.stdout.startswith(b"\xff\xd8") and result.stdout.endswith(b"\xff\xd9")
    assert b"Streaming floor route 1 -> 2 (reference 5" in result.stderr
    for options in (floor, ["--marker-length-m", "0.095"], floor + robot + ["--reference-id", "1"],
                    floor + robot + ["--clearance-m", "-1"], floor + robot + ["--cell-m", "0"]):
        result = subprocess.run(base + options, cwd=ROOT, capture_output=True, timeout=20)
        assert result.returncode != 0 and result.stdout == b""
