import subprocess
import sys
import xml.etree.ElementTree as ET
from math import pi
from pathlib import Path

import numpy as np
import pytest
from padlock.frames import enu_to_ned, flu_to_frd, optical_to_ned
from padlock.offline import SCENARIOS, Camera, render, run_trial
from padlock.vision import detect


def test_axes():
    assert enu_to_ned(1, 2, 3) == (2, 1, -3)
    assert flu_to_frd(1, 2, 3) == (1, -2, -3)
    assert optical_to_ned(1, 2, 3, 0) == (-2, 1, 3)
    assert optical_to_ned(1, 2, 3, pi / 2) == pytest.approx((-1, -2, 3))


def test_offset_recovered_from_pixels():
    camera = Camera()
    obs = detect(render(camera, 0.45, -0.3, 2), 1.25, camera)
    assert obs.stamp == 1.25
    assert (obs.north, obs.east, obs.depth) == pytest.approx((-0.45, 0.3, 2), abs=0.02)


def test_wrong_id_and_outside_camera():
    camera = Camera()
    assert detect(render(camera, 0, 0, 2, tag_id=1), 1, camera) is None
    assert detect(render(camera, 5, 0, 2), 1, camera) is None


def test_gazebo_cells_decode_to_target():
    script = Path(__file__).resolve().parents[4] / "simulation" / "pad.py"
    model = ET.fromstring(subprocess.check_output([sys.executable, script]))
    frame = np.full((480, 640), 255, np.uint8)
    for tile in model.findall(".//visual"):
        if tile.get("name") == "background":
            continue
        x, y, _ = map(float, tile.findtext("pose").split()[:3])
        u, v = round(320 + 500 * x), round(240 - 500 * y)
        frame[v - 10 : v + 10, u - 10 : u + 10] = 0
    assert detect(frame, 1, Camera()).tag_id == 0


@pytest.mark.parametrize(
    "case", [SCENARIOS[1], SCENARIOS[-2], SCENARIOS[-1]], ids=lambda c: c.name
)
def test_regression(case, tmp_path):
    result = run_trial(case, tmp_path)
    assert result["passed"]
    assert (tmp_path / f"{case.name}.csv").stat().st_size > 0
