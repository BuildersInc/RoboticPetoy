from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class PixelPose:
    center: tuple
    front: tuple
    outline: np.ndarray | None = None


class PoseEstimator:
    def detect(self, image_bgr, hint=None) -> PixelPose | None:
        """hint: optional (u, v, radius_px) where the user said the robot is; searched more thoroughly."""
        raise NotImplementedError


THOROUGH_PARAMETERS = dict(adaptiveThreshWinSizeMin=3, adaptiveThreshWinSizeMax=53, adaptiveThreshWinSizeStep=4,
                           minMarkerPerimeterRate=0.01, perspectiveRemovePixelPerCell=8,
                           perspectiveRemoveIgnoredMarginPerCell=0.25, errorCorrectionRate=0.8)


def make_detector(dictionary, overrides=None):
    if hasattr(cv2.aruco, 'ArucoDetector'):
        parameters = cv2.aruco.DetectorParameters()
    else:
        parameters = cv2.aruco.DetectorParameters_create()
    parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    # the marker sits in a white frame on the dark robot: the outer edge of that frame is found as a second,
    # slightly larger square. With the default (0.05) OpenCV keeps only the larger of two such close squares,
    # the frame, which has no valid code, and throws the real marker away.
    parameters.minMarkerDistanceRate = 0.0
    for name, value in (overrides or {}).items():
        setattr(parameters, name, value)
    if hasattr(cv2.aruco, 'ArucoDetector'):
        return cv2.aruco.ArucoDetector(dictionary, parameters).detectMarkers
    return lambda gray: cv2.aruco.detectMarkers(gray, dictionary, parameters=parameters)


class ArucoPoseEstimator(PoseEstimator):
    def __init__(self, dictionary='DICT_ARUCO_ORIGINAL', marker_id=0, upscale=2.0, roi_margin=80, hint_upscale=3.0):
        self.marker_id = marker_id
        self.upscale = max(1.0, float(upscale))
        self.hint_upscale = max(1.0, float(hint_upscale))
        self.roi_margin = int(roi_margin)
        self.last_outline = None
        self.dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary))
        self._detect = make_detector(self.dictionary)
        self._detect_thorough = make_detector(self.dictionary, THOROUGH_PARAMETERS)
        self._clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(4, 4))

    def _find(self, gray, offset, upscale=None, detector=None):
        # small markers (a few px per bit) are only decoded reliably after upscaling
        upscale = upscale or self.upscale
        if gray.size == 0:
            return None
        if upscale > 1.0:
            gray = cv2.resize(gray, None, fx=upscale, fy=upscale, interpolation=cv2.INTER_CUBIC)
        corners, ids, _ = (detector or self._detect)(gray)
        if ids is None:
            return None
        for marker_corners, marker_id in zip(corners, ids.flatten()):
            if int(marker_id) == self.marker_id:
                return marker_corners.reshape(4, 2).astype(np.float64) / upscale + offset
        return None

    @staticmethod
    def _crop(gray, x0, y0, x1, y1):
        h, w = gray.shape
        x0, y0 = max(int(x0), 0), max(int(y0), 0)
        x1, y1 = min(int(x1), w), min(int(y1), h)
        return gray[y0:y1, x0:x1], np.array([x0, y0], dtype=np.float64)

    def _search_hint(self, gray, hint):
        u, v, r = hint
        crop, offset = self._crop(gray, u - r, v - r, u + r, v + r)
        if crop.size == 0:
            return None
        enhanced = self._clahe.apply(crop)
        for image, upscale, detector in ((crop, self.hint_upscale, self._detect_thorough),
                                         (enhanced, self.upscale, self._detect),
                                         (enhanced, self.hint_upscale + 1, self._detect_thorough),
                                         (crop, self.hint_upscale + 1, self._detect_thorough)):
            points = self._find(image, offset, upscale, detector)
            if points is not None:
                return points
        return None

    def detect(self, image_bgr, hint=None):
        gray = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY)
        points = None
        if self.last_outline is not None:
            (x0, y0), (x1, y1) = self.last_outline.min(axis=0), self.last_outline.max(axis=0)
            m = self.roi_margin
            points = self._find(*self._crop(gray, x0 - m, y0 - m, x1 + m, y1 + m))
        if points is None and hint is not None:
            points = self._search_hint(gray, hint)
        if points is None:
            points = self._find(gray, np.zeros(2))
        self.last_outline = points
        if points is None:
            return None
        center = points.mean(axis=0)
        front = (points[0] + points[1]) / 2
        return PixelPose(tuple(center), tuple(front), points)


def create_estimator(method, node):
    if method == 'aruco':
        node.declare_parameter('aruco.dictionary', 'DICT_ARUCO_ORIGINAL')
        node.declare_parameter('aruco.marker_id', 50)
        node.declare_parameter('aruco.upscale', 2.0)
        node.declare_parameter('aruco.roi_margin', 80)
        node.declare_parameter('aruco.hint_upscale', 3.0)
        return ArucoPoseEstimator(node.get_parameter('aruco.dictionary').value,
                                  node.get_parameter('aruco.marker_id').value,
                                  node.get_parameter('aruco.upscale').value,
                                  node.get_parameter('aruco.roi_margin').value,
                                  node.get_parameter('aruco.hint_upscale').value)
    raise ValueError(f'unknown localization method {method}')
