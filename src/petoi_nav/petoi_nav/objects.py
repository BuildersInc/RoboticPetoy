"""Colour detection of objects lying on the field (red obstacles, blue target stone).

The camera image is warped into a metric top view of the field plus a small border, so the detection only
looks at the field (no reflections, no objects elsewhere in the room) and sizes are in metres.
"""
from dataclasses import dataclass

import cv2
import numpy as np

# HSV ranges (OpenCV: H 0..179); red wraps around 0, so it has two ranges
DEFAULT_COLORS = {
    'red': [((0, 90, 60), (10, 255, 255)), ((170, 90, 60), (179, 255, 255))],
    'blue': [((90, 60, 90), (130, 255, 255))],
}


@dataclass
class DetectedObject:
    color: str
    x: float          # centroid in field coordinates (m)
    y: float
    area_m2: float
    radius_m: float   # radius of a circle with the same area


def detect_objects(image_bgr, model, colors=None, border_m=0.02, px_per_m=1500.0, min_area_m2=0.00008,
                   ignore=()):
    """Returns the coloured blobs on the field, largest first.

    ignore: list of ((x1, y1), (x2, y2), distance) segments; blobs whose centre is closer are dropped
    (used for the robot body, which must not be mistaken for an object).
    """
    colors = colors or DEFAULT_COLORS
    b, s = border_m, px_per_m
    size = (int((model.width_m + 2 * b) * s), int((model.height_m + 2 * b) * s))
    # world -> top view pixel: u = (x + b) * s, v = (height + b - y) * s  (y up in the field, down in images)
    world_to_top = np.array([[s, 0, b * s], [0, -s, (model.height_m + b) * s], [0, 0, 1]])
    top = cv2.warpPerspective(image_bgr, world_to_top @ model.image_to_world, size)
    hsv = cv2.cvtColor(cv2.GaussianBlur(top, (5, 5), 0), cv2.COLOR_BGR2HSV)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    found = []
    for name, ranges in colors.items():
        mask = np.zeros(hsv.shape[:2], np.uint8)
        for low, high in ranges:
            mask |= cv2.inRange(hsv, np.array(low, np.uint8), np.array(high, np.uint8))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            area = cv2.contourArea(contour) / s ** 2
            if area < min_area_m2:
                continue
            m = cv2.moments(contour)
            u, v = m['m10'] / m['m00'], m['m01'] / m['m00']
            x, y = u / s - b, model.height_m + b - v / s
            if any(_distance_to_segment((x, y), p, q) < d for p, q, d in ignore):
                continue
            found.append(DetectedObject(name, float(x), float(y), float(area), float(np.sqrt(area / np.pi))))
    return sorted(found, key=lambda o: -o.area_m2)


def _distance_to_segment(p, a, b):
    ab, ap = np.subtract(b, a), np.subtract(p, a)
    t = 0.0 if not ab.any() else float(np.clip(np.dot(ap, ab) / np.dot(ab, ab), 0.0, 1.0))
    return float(np.linalg.norm(ap - t * ab))


def nodes_covered(lattice, obj, extra_m=0.01):
    """Grid nodes an object blocks: all nodes within its radius (+ extra), at least the nearest one."""
    nodes = {lattice.from_world(obj.x, obj.y)}
    reach = obj.radius_m + extra_m
    for row in range(lattice.rows):
        for col in range(lattice.cols):
            nx, ny = lattice.to_world(row, col)
            if np.hypot(nx - obj.x, ny - obj.y) <= reach:
                nodes.add((row, col))
    return sorted(nodes)
