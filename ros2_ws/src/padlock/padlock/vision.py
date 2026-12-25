"""Offline pinhole camera experiment for a horizontal pad and level aircraft."""

from dataclasses import dataclass
from math import hypot

import cv2
import numpy as np

from .frames import optical_to_ned
from .mission import Observation

TAG_SIZE_M = 0.32
FAMILY = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
# Ubuntu 24.04 ships the older OpenCV 4.6 contrib interface.
if hasattr(cv2.aruco, "ArucoDetector"):
    _find = cv2.aruco.ArucoDetector(FAMILY).detectMarkers
    marker = cv2.aruco.generateImageMarker
else:

    def _find(image):
        return cv2.aruco.detectMarkers(image, FAMILY)

    marker = cv2.aruco.drawMarker


@dataclass(frozen=True)
class Camera:
    width: int = 640
    height: int = 480
    focal_px: float = 320.0


def detect(image, stamp, camera, yaw=0.0, tag_id=0):
    """Estimate translation only. Reject ambiguous targets and clipped markers."""
    if image.shape != (camera.height, camera.width):
        raise ValueError("Expected a calibrated grayscale frame")
    corners, ids, _ = _find(image)
    if ids is None:
        return None
    matches = np.flatnonzero(ids.ravel() == tag_id)
    if len(matches) != 1:
        return None
    points = corners[matches[0]][0]
    sides = [hypot(*(points[i] - points[i - 1])) for i in range(4)]
    if min(sides) < 12 or max(sides) > 1.15 * min(sides):
        return None
    metres_per_pixel = TAG_SIZE_M / (sum(sides) / 4 + 1)
    u, v = points.mean(axis=0)
    north, east, depth = optical_to_ned(
        (u - (camera.width - 1) / 2) * metres_per_pixel,
        (v - (camera.height - 1) / 2) * metres_per_pixel,
        camera.focal_px * metres_per_pixel,
        yaw,
    )
    return Observation(stamp, tag_id, north, east, depth)
