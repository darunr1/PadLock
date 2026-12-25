"""Reproducible paired offline runs and post-flight evaluation of recorded SITL."""

import argparse
from bisect import bisect_left
import csv
from dataclasses import asdict
from datetime import datetime, timezone
import hashlib
import json
from math import hypot, isfinite
from pathlib import Path
import platform
import subprocess
import sys
from zipfile import ZipFile, ZIP_DEFLATED

import cv2
import numpy as np

from .mission import Config
from .offline import SCENARIOS, run_trial
from .vision import Camera


def read(path):
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def table(path, rows):
    with path.open("x", newline="") as f:
        w = csv.DictWriter(f, fieldnames=rows[0])
        w.writeheader()
        w.writerows(rows)


def join_truth(ticks, truth, case):
    """Nearest Gazebo sample within 100 ms. Never impute missing landing truth."""
    times = [float(t["sim_s"]) for t in truth]
    if (
        not times
        or not all(map(isfinite, times))
        or any(a >= b for a, b in zip(times, times[1:]))
    ):
        raise ValueError("missing or unordered ground truth")
    for row in ticks:
        t = float(row["sim_s"])
        i = bisect_left(times, t)
        j = min(
            (max(0, i - 1), min(i, len(times) - 1)), key=lambda j: abs(times[j] - t)
        )
        n = float(truth[j]["north_m"]) + case.start_n
        e = float(truth[j]["east_m"]) + case.start_e
        if abs(times[j] - t) > 0.1 or not isfinite(hypot(n, e)):
            n = e = float("nan")
        row.update(true_n_m=n, true_e_m=e, error_m=hypot(n, e))


def score(case, ticks, outcome, controller, sitl=False):
    guided = [r for r in ticks if int(r["guided"])]
    valid = sum(int(r["valid"]) for r in guided)
    violations = sum(not int(r["valid"]) and float(r["cmd_d_mps"]) > 0 for r in guided)
    recovery = any(r["phase"] == "RECOVER" and int(r["dropout"]) for r in ticks)
    injection = [r for r in ticks if int(r["dropout"])]
    stopped = bool(injection) and all(float(r["cmd_d_mps"]) == 0 for r in injection)
    final = outcome["outcome"]
    complete = final == "COMPLETE"
    confirmed = outcome.get("disarmed_confirmation", False) if sitl else complete
    touchdown = (
        next((r for r in ticks if int(r.get("confirmed", 0))), None)
        if sitl
        else (ticks[-1] if complete else None)
    )
    err = float(touchdown["error_m"]) if confirmed and touchdown else None
    if err is not None and not isfinite(err):
        err = None
    landed = bool(complete and err is not None and err <= 0.25)
    expected_abort = case.loss_seconds >= Config().recover_s
    abort_ok = final == "ABORT" and (
        not sitl or (confirmed and outcome.get("reason") == "supervisor abort")
    )
    if expected_abort:
        abort_ok &= bool(injection) and any(
            r["phase"] == "ABORT"
            and float(r["time_s"]) - float(injection[0]["time_s"])
            >= Config().recover_s - 1e-9
            for r in ticks
        )
    passed = (abort_ok if expected_abort else landed) and not violations
    if case.loss_phase:
        passed &= stopped and recovery
    return dict(
        controller=controller,
        scenario=case.name,
        group="fault" if case.loss_phase else "nominal",
        outcome=final,
        reason=outcome.get("reason", ""),
        passed=bool(passed),
        landing_success=landed,
        confirmed=confirmed,
        touchdown_error_m=err,
        duration_s=round(float(ticks[-1]["time_s"]), 4) if ticks else None,
        valid_ticks=valid,
        guided_ticks=len(guided),
        invalid_descent_ticks=violations,
        injected_ticks=len(injection),
        recovery_seen=recovery,
    )


def aggregate(rows, logs, sitl):
    errors = [
        r["touchdown_error_m"] for r in rows if r["touchdown_error_m"] is not None
    ]
    durations = [r["duration_s"] for r in rows if r["duration_s"] is not None]
    guided = sum(r["guided_ticks"] for r in rows)
    valid = sum(r["valid_ticks"] for r in rows)
    intervals = []
    for row in rows:
        ticks = logs[row["controller"], row["scenario"]]
        if sitl:
            intervals.extend(1000 * np.diff([float(r["wall_s"]) for r in ticks]))
        else:
            intervals.extend(float(r["compute_ms"]) for r in ticks)
    return dict(
        controller=rows[0]["controller"],
        group=rows[0]["group"],
        attempts=len(rows),
        passes=sum(r["passed"] for r in rows),
        landings=sum(r["landing_success"] for r in rows),
        error_n=len(errors),
        median_m=np.median(errors) if errors else None,
        rmse_m=np.sqrt(np.mean(np.square(errors))) if errors else None,
        max_m=max(errors, default=None),
        valid_ticks=valid,
        guided_ticks=guided,
        availability=valid / guided if guided else None,
        invalid_descent_ticks=sum(r["invalid_descent_ticks"] for r in rows),
        duration_n=len(durations),
        median_duration_s=np.median(durations) if durations else None,
        timing="wall interval" if sitl else "compute",
        timing_n=len(intervals),
        median_ms=np.median(intervals) if intervals else None,
        p95_ms=np.percentile(intervals, 95) if intervals else None,
    )


def flight_events(ticks):
    """First evidence of each milestone, in simulator seconds from prestream."""

    def first(predicate):
        return next((float(r["time_s"]) for r in ticks if predicate(r)), None)

    return dict(
        offboard_s=first(lambda r: r["offboard"] == "1"),
        armed_s=first(lambda r: r["armed"] == "1" and r["offboard"] == "1"),
        airborne_s=first(lambda r: r["armed"] == "1" and r["landed"] == "0"),
        acquire_s=first(lambda r: r["phase"] == "ACQUIRE"),
        align_s=first(
            lambda r: r["phase"] == "ALIGN" and r["valid"] == "1" and r["tag_id"] == "0"
        ),
        descend_s=first(
            lambda r: r["phase"] == "DESCEND"
            and r["valid"] == "1"
            and float(r["cmd_d_mps"]) > 0
        ),
        request_s=first(lambda r: r["request"] == "land"),
        auto_land_s=first(lambda r: r["auto_land"] == "1"),
        confirmed_s=first(lambda r: r["confirmed"] == "1" and r["landed"] == "1"),
        disarmed_s=first(lambda r: r["armed"] == "0" and r["confirmed"] == "1"),
    )


def verify_landing(ticks, *, require_guidance=True):
    milestones = flight_events(ticks)
    if not require_guidance:
        # An unexpected abort can still have a measurable fallback touchdown.
        for key in ("acquire_s", "align_s", "descend_s"):
            del milestones[key]
    events = list(milestones.values())
    if None in events or events != sorted(events):
        raise ValueError("missing or unordered landing milestones")
    handoff = next(r for r in ticks if r["request"] == "land")
    touchdown = next(r for r in ticks if r["confirmed"] == "1")
    if (
        touchdown["landed"] != "1"
        or int(touchdown["detector_us"]) <= int(handoff["detector_us"])
        or ticks[-1]["armed"] != "0"
        or ticks[-1]["landed"] != "1"
        or ticks[-1]["confirmed"] != "1"
    ):
        raise ValueError("missing landing evidence")


def recorded(directory, case, gain, fault="missing"):
    path = directory / case.name
    ticks = []
    try:
        meta = json.loads((path / "attempt.json").read_text())
        if (
            meta["kind"] != "sitl"
            or meta["case"] != asdict(case)
            or meta["fault"] != fault
            or meta["config"] != asdict(Config(gain=gain))
        ):
            raise ValueError("scenario/configuration mismatch")
        if (path / "failure.txt").exists() and not (path / "ticks.csv").exists():
            raise ValueError((path / "failure.txt").read_text())
        ticks = read(path / "ticks.csv")
        if not ticks:
            raise ValueError("empty telemetry")
        try:
            previous = None
            for r in ticks:
                for key in ("sim_s", "wall_s", "time_s", "cmd_d_mps"):
                    if not isfinite(float(r[key])):
                        raise ValueError("invalid telemetry")
                if previous and any(
                    float(r[key]) <= float(previous[key])
                    for key in ("sim_s", "wall_s", "time_s")
                ):
                    raise ValueError("non-advancing tick log")
                previous = r
                for key in (
                    "guided",
                    "valid",
                    "confirmed",
                    "dropout",
                    "landed",
                    "auto_land",
                    "armed",
                    "offboard",
                ):
                    if r[key] not in ("0", "1"):
                        raise ValueError("invalid telemetry")
                if r.get("request") is None or r.get("tag_id") is None:
                    raise ValueError("missing request or detection columns")
                if not r["phase"]:
                    raise ValueError("missing phase")
        except (KeyError, ValueError, TypeError):
            ticks = []
            raise ValueError("incomplete tick log")
        join_truth(ticks, read(path / "truth.csv"), case)
        if (path / "failure.txt").exists():
            failure = (path / "failure.txt").read_text()
            if (path / "outcome.json").is_file():
                reason = json.loads((path / "outcome.json").read_text()).get("reason")
                if reason:
                    failure += " (" + reason + ")"
            raise ValueError(failure)
        result = json.loads((path / "outcome.json").read_text())
        if ticks[-1]["phase"] != result["outcome"]:
            raise ValueError("inconsistent final state")
        if result.get("disarmed_confirmation"):
            verify_landing(ticks, require_guidance=result["outcome"] == "COMPLETE")
    except (OSError, ValueError, KeyError, TypeError) as exc:
        result = dict(outcome="FAILED", reason=str(exc))
    return ticks, result


def main():
    import matplotlib

    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path)
    parser.add_argument(
        "--sitl",
        type=Path,
        nargs="+",
        help="Primary suite and optionally the paired reduced-gain suite",
    )
    args = parser.parse_args()
    if args.sitl and (
        len(args.sitl) > 2 or not all((p / "suite.json").is_file() for p in args.sitl)
    ):
        parser.error("Expected one or two recorded SITL suites")
    utc = datetime.now(timezone.utc)
    out = args.output or Path("results") / utc.strftime("%Y%m%dT%H%M%S.%fZ")
    out.mkdir(parents=True)
    sitl = bool(args.sitl)
    runs = [("feedback", 1.2), ("baseline", 0.6)]
    if sitl:
        runs = runs[: len(args.sitl)]
    root = Path(__file__).parent
    meta = dict(
        kind="sitl" if sitl else "offline",
        utc=utc.isoformat(),
        platform=platform.platform(),
        python=platform.python_version(),
        opencv=cv2.__version__,
        numpy=np.__version__,
        matplotlib=matplotlib.__version__,
        inputs=[str(p) for p in args.sitl or []],
        seed=None,
        configs={label: asdict(Config(gain=gain)) for label, gain in runs},
        scenarios=[asdict(c) for c in SCENARIOS],
        source_sha256={
            p.name: hashlib.sha256(p.read_bytes()).hexdigest()
            for p in sorted(root.glob("*.py"))
        },
    )
    if not sitl:
        meta.update(dt_s=0.05, camera=asdict(Camera()))
    try:
        meta["revision"] = subprocess.check_output(
            ["git", "rev-parse", "HEAD"], text=True
        ).strip()
    except (OSError, subprocess.CalledProcessError):
        meta["revision"] = None
    (out / "manifest.json").write_text(json.dumps(meta, indent=2) + "\n")
    rows = []
    logs = {}
    for i, (label, gain) in enumerate(runs):
        dest = out / label
        dest.mkdir()
        for case in SCENARIOS:
            if sitl:
                ticks, result = recorded(args.sitl[i], case, gain)
            else:
                result = run_trial(case, dest, Config(gain=gain), instrument=True)
                ticks = read(dest / f"{case.name}.csv")
            logs[label, case.name] = ticks
            rows.append(score(case, ticks, result, label, sitl))
    table(out / "trials.csv", rows)
    if sitl:
        table(
            out / "events.csv",
            [
                dict(controller=label, scenario=scenario, **flight_events(ticks))
                for (label, scenario), ticks in logs.items()
            ],
        )
    summary = [
        aggregate(
            [r for r in rows if r["group"] == group and r["controller"] == label],
            logs,
            sitl,
        )
        for label, _ in runs
        for group in ("nominal", "fault")
    ]
    table(out / "metrics.csv", summary)
    if not sitl:
        with ZipFile(out / "ticks.zip", "x", ZIP_DEFLATED) as z:
            for p in sorted(out.glob("*/*.csv")):
                z.write(p, p.relative_to(out))
    from .plots import plot, error_distribution

    plot(out, logs, summary, meta["kind"])
    error_distribution(out, rows, meta["kind"])
    print(out)
    print((out / "metrics.csv").read_text())
    primary = summary[0]
    return int(
        not (
            primary["passes"] >= 9
            and primary["median_m"] is not None
            and primary["median_m"] <= 0.15
            and primary["invalid_descent_ticks"] == 0
            and summary[1]["passes"] == 5
        )
    )


if __name__ == "__main__":
    sys.exit(main())
