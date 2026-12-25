"""Calibrated downward camera on the pinned Gazebo X500. No world poses."""

from dataclasses import dataclass
from math import isfinite
import cv2
import numpy as np
from .mission import Observation
from .streams import valid_image
from .vision import TAG_SIZE_M, FAMILY

# The default OpenCV 4.6 quad filter can retain the outer white surround
# instead of the black tag edge in rendered images. Use AprilTag's quad finder.
if hasattr(cv2.aruco, "ArucoDetector"):
    _params = cv2.aruco.DetectorParameters()
    _params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
    _find = cv2.aruco.ArucoDetector(FAMILY, _params).detectMarkers
else:
    _params = cv2.aruco.DetectorParameters_create()
    _params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG

    def _find(gray):
        return cv2.aruco.detectMarkers(gray, FAMILY, parameters=_params)


# Corner order returned by ArUco for SOLVEPNP_ITERATIVE.
_H = TAG_SIZE_M / 2
_SQUARE = np.array([[-_H, _H, 0], [_H, _H, 0], [_H, -_H, 0], [-_H, -_H, 0]])


@dataclass(frozen=True)
class Intrinsics:
    width: int
    height: int
    k: tuple[float, ...]

    @classmethod
    def read(cls, info):
        k = tuple(info.k)
        if (
            info.width <= 0
            or info.height <= 0
            or len(k) != 9
            or not all(map(isfinite, k))
            or min(k[0], k[4]) <= 0
            or not 0 < k[2] < info.width
            or not 0 < k[5] < info.height
            or k[1]
            or k[3]
            or k[6:] != (0, 0, 1)
            or any(info.d)
        ):
            raise ValueError("Expected undistorted pinhole CameraInfo")
        return cls(info.width, info.height, k)

    def gray(self, image):
        if not valid_image(image) or (image.width, image.height) != (
            self.width,
            self.height,
        ):
            raise ValueError("Invalid or mismatched image")
        stride = image.step
        data = np.frombuffer(image.data, np.uint8).reshape(self.height, stride)
        if image.encoding == "mono8":
            return data[:, : self.width]
        channels = 4 if "a" in image.encoding else 3
        pixels = data[:, : self.width * channels].reshape(
            self.height, self.width, channels
        )
        code = (
            cv2.COLOR_RGB2GRAY if image.encoding.startswith("r") else cv2.COLOR_BGR2GRAY
        )
        return cv2.cvtColor(pixels, code)


def rotation(q):
    """Unit Hamilton quaternion, body FRD to local NED."""
    a = np.asarray(q, dtype=float)
    if a.shape != (4,) or not 0.99 <= np.linalg.norm(a) <= 1.01:
        raise ValueError("Invalid vehicle attitude")
    w, x, y, z = a / np.linalg.norm(a)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def estimate(
    gray: np.ndarray, camera: Intrinsics, stamp: float, q, mount_up_m=0.10
) -> Observation | None:
    """Tag centre relative to body origin, including tilt and sensor lever arm."""
    if gray.shape != (camera.height, camera.width) or gray.dtype != np.uint8:
        return None
    corners, ids, _ = _find(gray)
    if ids is None and camera.width <= 640:
        # The native quad finder intermittently misses small tilted tags.
        # Retry only undecoded images, preserving the original camera model,
        # source pixel limits, reprojection test and exact ID requirement.
        enlarged = cv2.resize(gray, None, fx=2, fy=2, interpolation=cv2.INTER_LINEAR)
        corners, ids, _ = _find(enlarged)
        corners = [quad / 2 for quad in corners]
    if ids is None or ids.ravel().tolist() != [0]:
        return None
    p = corners[0][0].astype(np.float64)
    if (
        p.min() < 2
        or (p >= [camera.width - 2, camera.height - 2]).any()
        or np.linalg.norm(p - np.roll(p, 1, axis=0), axis=1).min() < 12
    ):
        return None
    k = np.array(camera.k, float).reshape(3, 3)
    ok, r, t = cv2.solvePnP(_SQUARE, p, k, None, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok or not np.isfinite(t).all() or not 0.1 < t[2, 0] < 6:
        return None
    projected = cv2.projectPoints(_SQUARE, r, t, k, None)[0].reshape(-1, 2)
    if not np.max(np.linalg.norm(projected - p, axis=1)) <= 2:
        return None
    right, down, depth = t.ravel()
    n, e, d = rotation(q) @ [-down, right, depth - mount_up_m]
    if not d > 0:
        return None
    return Observation(stamp, 0, float(n), float(e), float(d))
