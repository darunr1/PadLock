"""Deterministic image-in-the-loop regression. Only this module owns world truth."""

import argparse
import csv
from dataclasses import dataclass
from math import hypot
from pathlib import Path
from statistics import median
from time import perf_counter

import numpy as np

from .mission import Config, Mission, Phase
from .vision import FAMILY, TAG_SIZE_M, Camera, detect, marker


@dataclass(frozen=True)
class Scenario:
    name: str
    start_n: float
    start_e: float
    loss_phase: Phase | None = None
    loss_seconds: float = 0.0


STARTS = [
    (0, 0),
    (0.6, 0.4),
    (-0.6, 0.4),
    (0.6, -0.4),
    (-0.6, -0.4),
    (0.9, 0),
    (0, -0.8),
    (-0.9, 0.2),
    (0.4, 0.9),
    (-0.3, -0.9),
]
SCENARIOS = [Scenario(f"nominal_{i:02}", *xy) for i, xy in enumerate(STARTS)] + [
    Scenario("align_short", 0.7, 0.3, Phase.ALIGN, 0.35),
    Scenario("align_long", -0.8, 0.5, Phase.ALIGN, 1.0),
    Scenario("descent_short", 0.5, -0.5, Phase.DESCEND, 0.25),
    Scenario("descent_long", -0.5, -0.7, Phase.DESCEND, 1.5),
    Scenario("descent_timeout", 0.3, 0.4, Phase.DESCEND, 3.0),
]


def render(camera, north, east, altitude, tag_id=0):
    """Vehicle NED horizontal position relative to pad. Fixed yaw zero."""
    frame = np.full((camera.height, camera.width), 255, np.uint8)
    if altitude <= 0.1:
        return frame
    scale = camera.focal_px / altitude
    side = round(TAG_SIZE_M * scale)
    left = round((camera.width - side) / 2 - east * scale)
    top = round((camera.height - side) / 2 + north * scale)
    if (
        side >= 8
        and 0 <= left <= camera.width - side
        and 0 <= top <= camera.height - side
    ):
        frame[top : top + side, left : left + side] = marker(FAMILY, tag_id, side)
    return frame


def run_trial(case, directory, config=Config(), *, instrument=False):
    camera = Camera()
    mission = Mission(config)
    n, e, height = case.start_n, case.start_e, 0.0
    dt = 0.05
    loss_start = None
    stopped = True
    recovered = False
    with (directory / f"{case.name}.csv").open("w", newline="") as file:
        log = csv.writer(file)
        log.writerow(
            [
                "time_s",
                "phase",
                "dropout",
                "observed_n_m",
                "observed_e_m",
                "cmd_n_mps",
                "cmd_e_mps",
                "cmd_d_mps",
                "true_n_m",
                "true_e_m",
                "height_m",
                "error_m",
            ]
            + (["guided", "valid", "compute_ms"] if instrument else [])
        )
        for tick in range(int(mission.cfg.mission_s / dt) + 2):
            now = tick * dt
            if (
                loss_start is None
                and case.loss_phase == mission.phase
                and now - mission.entered >= 0.25
            ):
                loss_start = now
            lost = loss_start is not None and now < loss_start + case.loss_seconds
            obs = None
            begin = perf_counter()
            guided = mission.phase in (
                Phase.ACQUIRE,
                Phase.ALIGN,
                Phase.DESCEND,
                Phase.RECOVER,
            )
            if not lost and guided:
                obs = detect(render(camera, n, e, height), now, camera)
            valid = mission.valid(obs, now)
            cmd = mission.step(now, height, obs, landed=height == 0)
            compute_ms = (perf_counter() - begin) * 1000
            if lost:
                stopped &= cmd.down == 0
                recovered |= cmd.phase == Phase.RECOVER
            log.writerow(
                [
                    round(now, 3),
                    cmd.phase.value,
                    int(lost),
                    obs.north if obs else "",
                    obs.east if obs else "",
                    cmd.north,
                    cmd.east,
                    cmd.down,
                    n,
                    e,
                    height,
                    hypot(n, e),
                ]
                + ([int(guided), int(valid), compute_ms] if instrument else [])
            )
            if cmd.phase in (Phase.ABORT, Phase.COMPLETE):
                break
            # Perfect velocity tracking. LAND delegates to a separate mock touchdown.
            n += cmd.north * dt
            e += cmd.east * dt
            height = max(
                0, height - (0.25 if cmd.phase == Phase.LAND else cmd.down) * dt
            )
    success = cmd.phase == Phase.COMPLETE and hypot(n, e) <= 0.25
    expected_abort = case.loss_seconds >= mission.cfg.recover_s
    passed = cmd.phase == Phase.ABORT if expected_abort else success
    if case.loss_phase:
        passed &= loss_start is not None and recovered and stopped
    return {
        "scenario": case.name,
        "outcome": cmd.phase.value,
        "success": success,
        "final_error_m": round(hypot(n, e), 5),
        "duration_s": round(now, 3),
        "dropout_started_s": round(loss_start, 3) if loss_start is not None else None,
        "passed": passed,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("results/offline"))
    args = parser.parse_args()
    args.output.mkdir(exist_ok=True, parents=True)
    rows = [run_trial(case, args.output) for case in SCENARIOS]
    with (args.output / "summary.csv").open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    nominal = [r for r in rows if r["scenario"].startswith("nominal")]
    good = [r for r in nominal if r["success"]]
    print(f"Offline only | {len(good)}/{len(nominal)} nominal touchdowns")
    if good:
        print(
            f"Median successful error: {median(r['final_error_m'] for r in good):.4f} m"
        )
    for row in rows[len(nominal) :]:
        print(row["scenario"], row["outcome"], "PASS" if row["passed"] else "FAIL")
    print(args.output / "summary.csv")
    return int(not all(r["passed"] for r in rows))


if __name__ == "__main__":
    raise SystemExit(main())
