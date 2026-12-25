from dataclasses import asdict
import json
import math
from pathlib import Path
from zipfile import ZipFile
import pytest

from padlock.benchmark import (
    recorded,
    score,
    join_truth,
    aggregate,
    verify_landing,
    flight_events,
)
from padlock.flight import inject
from padlock.mission import Config, Mission, Observation, Phase
from padlock.offline import SCENARIOS


@pytest.mark.parametrize("kind", ["missing", "wrong", "invalid", "stale"])
def test_injected_observation_blocks_guided_descent(kind):
    m = Mission()
    m.phase = Phase.DESCEND
    cmd = m.step(1.0, 1.0, inject(Observation(1.0, 0, 0.0, 0.0, 1.0), kind))
    assert cmd.phase == Phase.RECOVER and cmd.down == 0


@pytest.mark.parametrize(
    "obs",
    [object(), Observation(1.0, 0, None, 0.0, 3.0), Observation(1.0, False, 0, 0, 1)],
)
def test_malformed(obs):
    assert not Mission().valid(obs, 1.0)


def tick(t):
    return dict(
        guided="1",
        valid="0",
        dropout="1",
        phase="RECOVER",
        cmd_d_mps="0",
        time_s=str(t),
        sim_s=str(t),
        confirmed="0",
        error_m=".1",
    )


def test_abort_never_counted_as_landing():
    a, b = tick(0), tick(2)
    b["phase"] = "ABORT"
    case = SCENARIOS[-1]
    response = dict(outcome="ABORT")
    row = score(case, [a, b], response, "feedback")
    assert (
        row["passed"]
        and not row["landing_success"]
        and row["touchdown_error_m"] is None
    )
    assert not score(case, [a, b], response, "feedback", True)["passed"]
    a["cmd_d_mps"] = ".1"
    assert not score(case, [a, b], response, "feedback")["passed"]


def test_truth_requires_nearby_sample_and_confirmation():
    a, b = tick(1), tick(2)
    case = SCENARIOS[1]
    join_truth([a, b], [dict(sim_s=1.02, north_m=-0.6, east_m=-0.3)], case)
    assert a["error_m"] == pytest.approx(0.1) and math.isnan(b["error_m"])
    response = dict(outcome="COMPLETE", disarmed_confirmation=True)
    assert not score(case, [a, b], response, "feedback", True)["passed"]
    b["confirmed"] = "1"
    assert not score(case, [a, b], response, "feedback", True)["passed"]
    a["confirmed"] = "1"
    assert score(case, [a, b], response, "feedback", True)["passed"]


def test_missing_and_corrupt_records_stay_in_denominator(tmp_path):
    case = SCENARIOS[0]
    folder = tmp_path / case.name
    folder.mkdir()
    (folder / "attempt.json").write_text(
        json.dumps(
            dict(
                kind="sitl", case=asdict(case), fault="missing", config=asdict(Config())
            )
        )
    )
    (folder / "ticks.csv").write_text("sim_s,phase\n1,")
    rows = []
    logs = {}
    for c in SCENARIOS[:10]:
        ticks, result = recorded(tmp_path, c, 1.2)
        logs["feedback", c.name] = ticks
        rows.append(score(c, ticks, result, "feedback", True))
    summary = aggregate(rows, logs, True)
    assert summary["attempts"] == 10 and summary["passes"] == 0
    assert summary["median_m"] is None and summary["availability"] is None


def test_replay_confirmed_flight_and_reject_broken_handoff(tmp_path):
    archive = (
        Path(__file__).resolve().parents[4]
        / "results/phase2/sitl/attempts/51843723339.zip"
    )
    with ZipFile(archive) as z:
        for name in z.namelist():
            if name.endswith(
                (
                    "/ticks.csv",
                    "/attempt.json",
                    "/truth.csv",
                    "/outcome.json",
                    "/failure.txt",
                )
            ):
                z.extract(name, tmp_path)
    folder = next(tmp_path.rglob("nominal_01")).parent
    ticks, result = recorded(folder, SCENARIOS[1], 1.2)
    assert result["outcome"] == "COMPLETE"
    assert flight_events(ticks)["confirmed_s"] == pytest.approx(29.952)
    for key, replacement in (
        ("auto_land", "0"),
        ("tag_id", "1"),
        ("request", ""),
        ("detector_us", "1"),
    ):
        with pytest.raises(ValueError):
            verify_landing([dict(r, **{key: replacement}) for r in ticks])
    folder = next(tmp_path.rglob("descent_long")).parent
    ticks, result = recorded(folder, SCENARIOS[-2], 1.2)
    assert result["outcome"] == "FAILED" and "telemetry" in result["reason"]
    assert flight_events(ticks)["confirmed_s"] is None
