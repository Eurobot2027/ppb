"""Metric A* on the floor plane defined by a flat reference ArUco marker.

Requires measured intrinsics and marker size. The floor frame is the reference
marker's own frame: origin at its center, x/y in the floor plane, z up toward the
camera. Positions are relative to that marker, not Eurobot field coordinates.
The robot is a circle enclosing its rectangular footprint; obstacle markers are
circles enclosing a square footprint centered on the marker.
"""
import math

import cv2
import numpy as np

from .path_planning import astar_path, simplify_path

CELL_M = 0.01
MARGIN_M = 0.3
MAX_GRID_CELLS = 1_000_000


def robot_radius(length_m, width_m, clearance_m):
    # Half the footprint diagonal keeps the route clear for any robot heading.
    return math.hypot(length_m, width_m) / 2 + clearance_m


def to_floor(reference_pose, points_cam):
    """Camera-optical points (N x 3, metres) to the reference marker's floor frame."""
    rotation, _ = cv2.Rodrigues(np.asarray(reference_pose["rvec_rad"], dtype=np.float64))
    translation = np.asarray(reference_pose["tvec_m"], dtype=np.float64)
    # Row-vector form of rotation.T @ (p - t).
    return (np.asarray(points_cam, dtype=np.float64).reshape(-1, 3) - translation) @ rotation


def plan_floor_route(detections, start_id, goal_id, reference_id, *, robot_radius_m,
                     obstacle_size_m, cell_m=CELL_M, margin_m=MARGIN_M):
    """Return (route_xy_m, error, info); route is None with an error message on failure."""
    if cell_m <= 0 or robot_radius_m < 0 or obstacle_size_m < 0 or margin_m < 0:
        raise ValueError("Positive cell size and non-negative sizes required")
    by_id = {item["id"]: item for item in detections}
    if len(by_id) != len(detections):
        return None, "Duplicate marker IDs; use unique markers", None
    for marker_id, role in ((reference_id, "Floor reference"), (start_id, "Robot"),
                            (goal_id, "Goal")):
        if marker_id not in by_id:
            return None, f"{role} marker {marker_id} not visible", None
        if by_id[marker_id]["pose"] is None:
            return None, f"{role} marker {marker_id} has no metric pose", None

    reference = by_id[reference_id]["pose"]
    posed = [i for i, item in by_id.items() if item["pose"] is not None]
    floor = dict(zip(posed, to_floor(reference, [by_id[i]["pose"]["tvec_m"] for i in posed])))
    info = dict(positions={i: tuple(p[:2]) for i, p in floor.items()},
                heights={i: float(p[2]) for i, p in floor.items()},
                robot_radius_m=robot_radius_m, obstacles=[])

    obstacle_radius = obstacle_size_m / math.sqrt(2)
    for marker_id in posed:
        if marker_id not in (start_id, goal_id, reference_id):
            info["obstacles"].append(dict(
                marker_id=marker_id, center=floor[marker_id][:2],
                radius_m=obstacle_radius, inflated_m=obstacle_radius + robot_radius_m))

    points = np.array([floor[start_id][:2], floor[goal_id][:2]]
                      + [o["center"] for o in info["obstacles"]])
    pad = margin_m + robot_radius_m
    origin = points.min(axis=0) - pad
    shape = np.ceil((points.max(axis=0) + pad - origin) / cell_m).astype(int) + 1
    if shape[0] * shape[1] > MAX_GRID_CELLS:
        return None, "Planning area too large; increase the cell size", info

    # Cell (x, y) covers floor [origin + (x, y) * cell, origin + (x + 1, y + 1) * cell).
    xs = origin[0] + (np.arange(shape[0]) + 0.5) * cell_m
    ys = origin[1] + (np.arange(shape[1]) + 0.5) * cell_m
    occupancy = np.zeros((shape[1], shape[0]), np.uint8)
    for obstacle in info["obstacles"]:
        cx, cy = obstacle["center"]
        occupancy |= (np.hypot(xs[None, :] - cx, ys[:, None] - cy)
                      <= obstacle["inflated_m"]).astype(np.uint8)
    info.update(occupancy=occupancy, origin=origin, cell_m=cell_m)

    def cell(xy):
        return tuple(int(v) for v in np.clip((np.asarray(xy) - origin) // cell_m, 0, shape - 1))

    start_cell, goal_cell = cell(floor[start_id][:2]), cell(floor[goal_id][:2])
    if occupancy[start_cell[1], start_cell[0]]:
        return None, "Robot is inside an obstacle's clearance", info
    if occupancy[goal_cell[1], goal_cell[0]]:
        return None, "Goal is inside an obstacle's clearance", info
    cells = astar_path(occupancy, start_cell, goal_cell)
    if cells is None:
        return None, "No obstacle-free floor route found", info

    # Simplify on integer cells so collinearity tests are exact, then convert.
    route = [tuple(origin + (np.asarray(c) + 0.5) * cell_m) for c in simplify_path(cells)]
    route[0] = tuple(floor[start_id][:2])
    if len(route) == 1:
        route.append(tuple(floor[goal_id][:2]))
    else:
        route[-1] = tuple(floor[goal_id][:2])
    info["length_m"] = float(sum(math.dist(a, b) for a, b in zip(route, route[1:])))
    return route, None, info


def project_floor(points_xy, reference_pose, camera_matrix, dist_coeffs):
    """Project floor points (z = 0) into the image as integer pixels, or None."""
    points = np.column_stack([np.asarray(points_xy, dtype=np.float64).reshape(-1, 2),
                              np.zeros(len(points_xy))])
    # Points behind the camera cannot be drawn meaningfully.
    rotation, _ = cv2.Rodrigues(np.asarray(reference_pose["rvec_rad"], dtype=np.float64))
    depth = points @ rotation.T[:, 2] + reference_pose["tvec_m"][2]
    if (depth <= 0).any():
        return None
    pixels, _ = cv2.projectPoints(points, np.asarray(reference_pose["rvec_rad"], np.float64),
                                  np.asarray(reference_pose["tvec_m"], np.float64),
                                  camera_matrix, dist_coeffs)
    pixels = pixels.reshape(-1, 2)
    if not np.isfinite(pixels).all() or np.abs(pixels).max() > 1e5:
        return None
    return np.round(pixels).astype(np.int32)


def _circle(center, radius, count=48):
    angles = np.linspace(0, 2 * np.pi, count, endpoint=False)
    return np.column_stack([center[0] + radius * np.cos(angles),
                            center[1] + radius * np.sin(angles)])


def draw_floor_overlay(frame, route, info, reference_pose, camera_matrix, dist_coeffs,
                       start_id, goal_id):
    """Draw clearance circles and the floor route, in perspective, onto frame."""
    if info is None:
        return frame

    def polyline(points_xy, color, closed, thickness):
        pixels = project_floor(points_xy, reference_pose, camera_matrix, dist_coeffs)
        if pixels is not None:
            cv2.polylines(frame, [pixels.reshape(-1, 1, 2)], closed, color, thickness)

    for obstacle in info["obstacles"]:
        polyline(_circle(obstacle["center"], obstacle["inflated_m"]), (0, 140, 255), True, 2)
    if start_id in info["positions"]:
        polyline(_circle(info["positions"][start_id], info["robot_radius_m"]),
                 (255, 0, 255), True, 2)
    if route:
        polyline(route, (255, 255, 0), False, 3)
        cv2.putText(frame, f"Floor route {start_id} -> {goal_id}: {info['length_m']:.2f} m",
                    (10, 55), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
    if start_id in info["heights"]:
        cv2.putText(frame, f"Robot marker height {info['heights'][start_id]:.3f} m",
                    (10, frame.shape[0] - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 0, 255), 2)
    return frame
