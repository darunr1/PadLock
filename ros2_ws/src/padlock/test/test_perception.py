from math import sqrt
from types import SimpleNamespace

import numpy as np
import pytest
from padlock.perception import Intrinsics, estimate, rotation
from padlock.vision import marker, FAMILY


def info():
    return SimpleNamespace(
        width=640, height=480, k=[500.0, 0, 300.0, 0, 500.0, 220.0, 0, 0, 1], d=[]
    )


def test_stride_and_calibration():
    data = info()
    cam = Intrinsics.read(data)
    frame = SimpleNamespace(
        width=640, height=480, encoding="rgb8", step=1924, data=bytes(1924 * 480)
    )
    assert cam.gray(frame).shape == (480, 640)
    frame.step = 1920
    with pytest.raises(ValueError):
        cam.gray(frame)
    data.d = [0.1]
    with pytest.raises(ValueError):
        Intrinsics.read(data)
    data.d = []
    data.k[2] = float("nan")
    with pytest.raises(ValueError):
        Intrinsics.read(data)


@pytest.mark.parametrize("dx,dy", [(0, 0), (-75, 50), (50, -100)])
def test_known_stationary_poses(dx, dy):
    cam = Intrinsics.read(info())
    image = np.full((480, 640), 255, np.uint8)
    # AprilTag returns pixel edges. At 2 m the black square spans 500*0.32/2 pixels.
    image[180 + dy : 260 + dy, 260 + dx : 340 + dx] = marker(FAMILY, 0, 80)
    obs = estimate(image, cam, 1.0, [sqrt(0.5), 0, 0, sqrt(0.5)])
    assert obs is not None
    assert (obs.north, obs.east, obs.depth) == pytest.approx(
        (-dx / 250, -dy / 250, 1.90), abs=0.01
    )


def test_tilt_and_invalid_quaternion():
    assert rotation([sqrt(0.5), 0, sqrt(0.5), 0]) @ [0, 0, 1] == pytest.approx(
        [1, 0, 0]
    )
    with pytest.raises(ValueError):
        rotation([0] * 4)
