"""Replay the Gazebo camera evidence using the actual K and raw pixels."""

import ast
import csv
from math import sqrt
from pathlib import Path

import cv2
import pytest
from padlock.perception import estimate, Intrinsics

EVIDENCE = Path(__file__).resolve().parents[4] / "results/phase2/calibration"


@pytest.mark.parametrize("index", range(3))
def test_absent_marker_does_not_produce_pose(index):
    case = EVIDENCE / "51836677998"
    with (case / "calibration.csv").open() as f:
        records = [row for row in csv.DictReader(f) if int(row["pose"]) == index]
    assert len(records) == 10 and all(r["passed"] == "False" for r in records)
    frame = cv2.imread(str(case / f"fixture{index}.png"), cv2.IMREAD_GRAYSCALE)
    assert frame.shape == (960, 1280)
    camera = Intrinsics(1280, 960, ast.literal_eval(records[0]["K"]))
    assert estimate(frame, camera, 1.0, [sqrt(0.5), 0.0, 0.0, sqrt(0.5)], 0) is None


@pytest.mark.parametrize("index", range(3))
def test_rendered_marker_poses(index):
    case = EVIDENCE / "51841558473"
    with (case / "calibration.csv").open() as f:
        row = next(r for r in csv.DictReader(f) if int(r["pose"]) == index)
    frame = cv2.imread(str(case / f"fixture{index}.png"), cv2.IMREAD_GRAYSCALE)
    camera = Intrinsics(1280, 960, ast.literal_eval(row["K"]))
    obs = estimate(frame, camera, 1.0, [sqrt(0.5), 0.0, 0.0, sqrt(0.5)], 0)
    assert obs and obs.tag_id == 0
    assert (obs.north - float(row["expected_n"])) ** 2 + (
        obs.east - float(row["expected_e"])
    ) ** 2 <= 0.05**2
    assert abs(obs.depth - float(row["expected_d"])) <= 0.15
