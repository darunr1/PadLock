"""Overlay recorded controller state and evaluation telemetry on real SITL frames.

No synthesized camera views. Index captures by their original timestamps.
"""

import argparse
from bisect import bisect_right
import csv
import json
import math
from pathlib import Path
import tempfile
from types import SimpleNamespace
import cv2
import numpy as np
from padlock.benchmark import join_truth, read
from encode import encode

WHITE = (247, 245, 238)
MUTED = (195, 178, 152)
TEAL = (192, 222, 73)
ORANGE = (64, 169, 250)
NAVY = (43, 26, 13)


def caption(view, xy, text, scale=0.54, color=WHITE, bold=False):
    cv2.putText(
        view,
        text,
        xy,
        cv2.FONT_HERSHEY_DUPLEX,
        scale,
        color,
        2 if bold else 1,
        cv2.LINE_AA,
    )


def panel(photo, ticks, index, case, scale_m):
    tick = ticks[index]
    canvas = np.full((600, 1024, 3), NAVY, np.uint8)
    canvas[60:540, 24:664] = photo[:480, :640]
    caption(canvas, (24, 37), "PADLOCK", 0.74, TEAL, True)
    caption(canvas, (160, 36), "PX4 SITL   /   GAZEBO   /   " + case.name.upper(), 0.50)
    caption(canvas, (560, 36), f"{float(tick['time_s']):05.2f} s", 0.54)
    caption(canvas, (698, 36), "MISSION STATE", 0.5, MUTED)
    phase = tick["phase"]
    alert = phase in ("RECOVER", "ABORT")
    caption(canvas, (696, 82), phase, 0.96, ORANGE if alert else TEAL, True)
    caption(
        canvas, (698, 120), "PX4   " + ("ARMED" if int(tick["armed"]) else "DISARMED")
    )
    mode = (
        "AUTO LAND"
        if int(tick["auto_land"])
        else "OFFBOARD"
        if int(tick["offboard"])
        else "OTHER"
    )
    caption(canvas, (698, 148), "MODE   " + mode)
    tag = (
        "Observation masked"
        if int(tick["dropout"])
        else (
            "Tag 0 valid"
            if int(tick["valid"])
            else "No valid tag"
            if int(tick["guided"])
            else "Visual guidance inactive"
        )
    )
    caption(canvas, (24, 576), tag, 0.55, ORANGE if alert else TEAL)
    if tick["valid"] == "1":
        error = math.hypot(float(tick["observed_n_m"]), float(tick["observed_e_m"]))
        caption(canvas, (325, 576), f"Visual offset   {error:.3f} m", 0.55)
    elif tick["confirmed"] == "1":
        caption(canvas, (325, 576), "PX4 landed flag confirmed", 0.55, TEAL)
    elif tick["heartbeat"] == "1":
        caption(
            canvas,
            (325, 576),
            f"Down request   {float(tick['cmd_d_mps']):+.2f} m/s",
            0.55,
        )
    caption(canvas, (698, 195), "GAZEBO TRACK   /   NORTH UP", 0.46, MUTED)

    def point(r):
        n, e = float(r["true_n_m"]), float(r["true_e_m"])
        if math.isfinite(n + e):
            return (round(844 + e * 135 / scale_m), round(353 - n * 135 / scale_m))

    for v in range(-2, 3):
        cv2.line(canvas, (704, 353 + v * 70), (984, 353 + v * 70), (75, 54, 32))
        cv2.line(canvas, (844 + v * 70, 213), (844 + v * 70, 493), (75, 54, 32))
    cv2.circle(canvas, (844, 353), round(0.25 * 135 / scale_m), MUTED, 1, cv2.LINE_AA)
    cv2.drawMarker(canvas, (844, 353), WHITE, cv2.MARKER_CROSS, 10, 1)
    last = None
    for r in ticks[: index + 1]:
        current = point(r)
        if last and current:
            cv2.line(canvas, last, current, TEAL, 2, cv2.LINE_AA)
        last = current
    if last:
        cv2.circle(canvas, last, 5, ORANGE, -1, cv2.LINE_AA)
        caption(canvas, (698, 575), f"Pad distance   {tick['error_m']:.3f} m", 0.56)
    caption(canvas, (698, 529), "Ring = 0.25 m landing radius", 0.47, MUTED)
    return canvas


def summary(ticks, assessment):
    """Keep end-of-log evidence separate when disarm follows the final photo."""
    card = np.full((600, 1024, 3), NAVY, np.uint8)
    caption(card, (56, 75), "PADLOCK   /   PX4 SITL     +     GAZEBO", 0.68, TEAL, True)
    caption(
        card, (56, 146), "Flight log   /   " + assessment["scenario"], 0.92, WHITE, True
    )
    predicates = (
        ("Airborne", lambda r: r["armed"] == "1" and r["landed"] == "0"),
        ("Valid tag", lambda r: r["valid"] == "1"),
        ("Descent", lambda r: r["phase"] == "DESCEND"),
        ("PX4 AUTO_LAND", lambda r: r["auto_land"] == "1"),
        ("Touchdown confirmed", lambda r: r["confirmed"] == "1"),
        (
            "Disarmed after landing",
            lambda r: r["confirmed"] == "1" and r["armed"] == "0",
        ),
    )
    for i, (event, condition) in enumerate(predicates):
        t = next((float(r["time_s"]) for r in ticks if condition(r)), None)
        caption(card, (56, 220 + 48 * i), event, 0.63)
        caption(
            card,
            (370, 220 + 48 * i),
            f"{t:.2f} s" if t is not None else "--",
            0.63,
            TEAL,
        )
    caption(card, (595, 220), "RECORDED OUTCOME", 0.55, MUTED)
    caption(
        card,
        (595, 277),
        assessment["outcome"],
        1.0,
        TEAL if assessment["passed"] else ORANGE,
        True,
    )
    error = assessment["touchdown_error_m"]
    if error is not None:
        caption(card, (595, 372), "HORIZONTAL ERROR", 0.55, MUTED)
        caption(card, (595, 430), f"{error * 100:.2f} cm", 1.0, WHITE, True)
    caption(
        card,
        (56, 547),
        "Simulator seconds    /    Gazebo position at first PX4 landing confirmation",
        0.55,
        MUTED,
    )
    return card


def make(directory, output):
    meta = json.loads((directory / "attempt.json").read_text())
    if meta["kind"] != "sitl":
        raise ValueError("Expected a recorded SITL mission")
    case = SimpleNamespace(**meta["case"])
    ticks = read(directory / "ticks.csv")
    join_truth(ticks, read(directory / "truth.csv"), case)
    times = [float(t["sim_s"]) for t in ticks]
    extent = max([1.0] + [r["error_m"] for r in ticks if math.isfinite(r["error_m"])])
    frames = read(directory / "frames.csv")
    with tempfile.TemporaryDirectory(dir=output.parent) as scratch:
        work = Path(scratch)
        (work / "frames").mkdir()
        with (work / "frames.csv").open("w", newline="") as file:
            writer = csv.DictWriter(file, fieldnames=frames[0])
            writer.writeheader()
            for i, row in enumerate(frames):
                name = f"{i:05d}.jpg"
                index = bisect_right(times, float(row["tick_sim_s"])) - 1
                if (
                    row["file"] != name
                    or index < 0
                    or ticks[index]["phase"] != row["phase"]
                ):
                    raise ValueError("Capture and controller tick do not match")
                photo = cv2.imread(str(directory / "frames" / name))
                rendered = panel(photo, ticks, index, case, extent)
                if not cv2.imwrite(str(work / "frames" / name), rendered):
                    raise OSError(name)
                writer.writerow(row)
        assessment = json.loads((directory / "assessment.json").read_text())
        if assessment["scenario"] != case.name:
            raise ValueError("Scenario mismatch")
        if not cv2.imwrite(
            str(work / "frames/summary.jpg"), summary(ticks, assessment)
        ):
            raise OSError("summary.jpg")
        encode(work, summary=True)
        if output.exists():
            raise FileExistsError(output)
        (work / "onboard.mp4").rename(output)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("directory", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    make(args.directory, args.output)
