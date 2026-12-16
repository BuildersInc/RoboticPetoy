import json
import math
import os
import sys
from dataclasses import dataclass

import cv2
import numpy as np


def order_corners(corners):
    corners = np.asarray(corners, dtype=np.float64).reshape(4, 2)
    total = corners.sum(axis=1)
    difference = corners[:, 1] - corners[:, 0]
    top_left, bottom_right = corners[np.argmin(total)], corners[np.argmax(total)]
    top_right, bottom_left = corners[np.argmin(difference)], corners[np.argmax(difference)]
    return np.array([bottom_left, bottom_right, top_right, top_left])


def has_display():
    return sys.platform != 'linux' or bool(os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY'))


def _draw_selection(image_bgr, points):
    canvas = image_bgr.copy()
    if len(points) > 1:
        cv2.polylines(canvas, [np.array(points, dtype=np.int32)], len(points) == 4, (255, 255, 0), 2)
    for point in points:
        cv2.drawMarker(canvas, point, (0, 0, 255), cv2.MARKER_CROSS, 20, 2)
    cv2.putText(canvas, 'Click 4 field corners, Enter=ok, Backspace=undo, Esc=cancel',
                (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
    return canvas


def select_corners_manually(get_frame, title='Field calibration', should_stop=lambda: False):
    if not has_display():
        return None, 'no display for manual calibration'
    points = []

    def on_mouse(event, x, y, *_):
        if event == cv2.EVENT_LBUTTONDOWN and len(points) < 4:
            points.append((x, y))

    cv2.namedWindow(title, cv2.WINDOW_NORMAL)
    cv2.setMouseCallback(title, on_mouse)
    try:
        while not should_stop():
            frame = get_frame()
            if frame is None:
                cv2.waitKey(50)
                continue
            cv2.imshow(title, _draw_selection(frame, points))
            key = cv2.waitKey(30) & 0xFF
            if cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) < 1 or key == 27:
                return None, 'manual calibration cancelled'
            if key in (8, 127) and points:
                points.pop()
            elif key in (10, 13) and len(points) == 4:
                return order_corners(points), 'ok'
        return None, 'manual calibration interrupted'
    finally:
        cv2.destroyWindow(title)
        cv2.waitKey(1)


@dataclass
class FieldModel:
    corners_px: np.ndarray
    width_m: float
    height_m: float
    rows: int
    cols: int
    image_size: tuple
    method: str = 'manual'

    def __post_init__(self):
        self.corners_px = np.asarray(self.corners_px, dtype=np.float64).reshape(4, 2)
        world = np.array([[0, 0], [self.width_m, 0], [self.width_m, self.height_m], [0, self.height_m]])
        self.image_to_world = cv2.getPerspectiveTransform(
            self.corners_px.astype(np.float32), world.astype(np.float32)).astype(np.float64)
        self.world_to_image = np.linalg.inv(self.image_to_world)

    @classmethod
    def from_homography(cls, corners_px, image_to_world, width_m, height_m, rows, cols, image_size, method):
        model = cls(corners_px, width_m, height_m, rows, cols, image_size, method)
        model.image_to_world = np.asarray(image_to_world, dtype=np.float64).reshape(3, 3)
        model.world_to_image = np.linalg.inv(model.image_to_world)
        return model

    @property
    def cell_width(self):
        return self.width_m / self.cols

    @property
    def cell_height(self):
        return self.height_m / self.rows

    def pixel_to_world(self, points):
        points = np.asarray(points, dtype=np.float64).reshape(-1, 1, 2)
        return cv2.perspectiveTransform(points, self.image_to_world).reshape(-1, 2)

    def world_to_pixel(self, points):
        points = np.asarray(points, dtype=np.float64).reshape(-1, 1, 2)
        return cv2.perspectiveTransform(points, self.world_to_image).reshape(-1, 2)

    def world_to_cell(self, x, y):
        return (min(self.rows - 1, max(0, int(math.floor(y / self.cell_height)))),
                min(self.cols - 1, max(0, int(math.floor(x / self.cell_width)))))

    def inside(self, x, y):
        return 0.0 <= x <= self.width_m and 0.0 <= y <= self.height_m

    def cell_to_world(self, row, col):
        return ((col + 0.5) * self.cell_width, (row + 0.5) * self.cell_height)

    def pixel_to_cell(self, u, v):
        x, y = self.pixel_to_world([(u, v)])[0]
        return self.world_to_cell(x, y) if self.inside(x, y) else None

    def cell_polygon_px(self, row, col):
        x0, y0 = col * self.cell_width, row * self.cell_height
        x1, y1 = x0 + self.cell_width, y0 + self.cell_height
        return self.world_to_pixel([(x0, y0), (x1, y0), (x1, y1), (x0, y1)])

    def save(self, path):
        path = os.path.expanduser(path)
        os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
        with open(path, 'w') as file:
            json.dump({'corners_px': self.corners_px.tolist(), 'image_size': list(self.image_size),
                       'method': self.method}, file, indent=2)

    @classmethod
    def load(cls, path, width_m, height_m, rows, cols):
        with open(os.path.expanduser(path)) as file:
            data = json.load(file)
        return cls(np.array(data['corners_px']), width_m, height_m, rows, cols,
                   tuple(data['image_size']), data.get('method', 'file'))


def cells_for_size(length_m, cell_size):
    return max(1, int(round(length_m / cell_size)))


class Lattice:
    """Navigation nodes of the field: the grid corners (line intersections) or the cell centers.

    Goals, obstacles, planning and the robot's cell all use (row, col) indices of these nodes.
    With targets='corners' there are (rows + 1) x (cols + 1) nodes, node (0, 0) is the field origin.
    """

    def __init__(self, width_m, height_m, rows, cols, targets='corners', cell_size=0.0):
        if targets not in ('corners', 'centers'):
            raise ValueError(f"grid.targets must be 'corners' or 'centers', not {targets!r}")
        self.at_corners = targets == 'corners'
        self.width_m, self.height_m = width_m, height_m
        if cell_size > 0:
            # fixed square spacing from the field origin; the number of cells follows from the field size
            rows, cols = cells_for_size(height_m, cell_size), cells_for_size(width_m, cell_size)
            self.cell_width = self.cell_height = cell_size
        else:
            self.cell_width, self.cell_height = width_m / cols, height_m / rows
        self.field_rows, self.field_cols = rows, cols
        extra = 1 if self.at_corners else 0
        self.rows, self.cols = rows + extra, cols + extra
        self.offset = 0.0 if self.at_corners else 0.5

    @classmethod
    def from_model(cls, model, targets, cell_size=0.0):
        return cls(model.width_m, model.height_m, model.rows, model.cols, targets, cell_size)

    @property
    def shape(self):
        return self.rows, self.cols

    def contains(self, row, col):
        return 0 <= row < self.rows and 0 <= col < self.cols

    def to_world(self, row, col):
        return ((col + self.offset) * self.cell_width, (row + self.offset) * self.cell_height)

    def from_world(self, x, y):
        """Nearest node, clamped to the lattice."""
        row = int(math.floor(y / self.cell_height - self.offset + 0.5))
        col = int(math.floor(x / self.cell_width - self.offset + 0.5))
        return min(self.rows - 1, max(0, row)), min(self.cols - 1, max(0, col))


def model_from_msg(msg):
    if not msg.valid:
        return None
    return FieldModel.from_homography(
        np.array(msg.corners_px).reshape(4, 2), np.array(msg.image_to_world), msg.width_m, msg.height_m,
        msg.rows, msg.cols, (msg.image_width, msg.image_height), msg.method)


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def correct_parallax(model, points, object_height, camera_height):
    """World points of something object_height above the field, seen from a camera camera_height above it,
    moved to where they really are (the camera sees raised points further away from the image centre)."""
    points = np.asarray(points, dtype=np.float64)
    if object_height <= 0 or camera_height <= object_height:
        return points
    w, h = model.image_size
    nadir = model.pixel_to_world([(w / 2, h / 2)])[0]
    return nadir + (points - nadir) * (1 - object_height / camera_height)

