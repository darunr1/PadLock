from dataclasses import replace
import csv
from math import cos, radians
from pathlib import Path
import pytest
from padlock.flight import Flight, GroundCheck, State
from padlock.mission import Mission, Phase, Observation

GROUND = State(True, True, False, False, False, True, 1, 0.0, 0, settled=True)
ACTIVE = replace(GROUND, armed=True, offboard=True)
AIR = replace(ACTIVE, landed=False, z_m=-3.0)
AUTO = replace(AIR, offboard=False, auto_land=True)


def launch():
    f = Flight(Mission())
    for i in range(25):
        out = f.step(i * 0.05, GROUND, None)
        assert out.heartbeat and not out.request
    assert f.step(1.25, GROUND, None).request == "mode"
    for i in range(26, 35):
        assert not f.step(i * 0.05, replace(GROUND, offboard=True), None).request
    assert f.step(1.75, replace(GROUND, offboard=True), None).request == "arm"
    assert f.step(1.8, ACTIVE, None).command.phase == Phase.TAKEOFF
    f.step(1.9, AIR, None)
    return f


def handoff():
    f = launch()
    for i in range(20, 26):
        f.step(i / 10, AIR, Observation(i / 10, 0, 0, 0, 3))
    out = f.step(2.6, replace(AIR, z_m=-0.5), Observation(2.6, 0, 0, 0, 0.5))
    assert out.request == "land" and not f.done
    return f


def test_handoff_needs_auto_land_new_landed_sample_and_disarm():
    f = handoff()
    assert not f.step(2.7, AUTO, None).heartbeat
    f.step(2.8, replace(AUTO, landed=True), None)
    assert not f.touchdown
    f.step(2.9, replace(AUTO, landed=True, detector_us=2), None)
    assert f.touchdown and not f.done
    assert (
        f.step(3, replace(GROUND, detector_us=2), None).command.phase == Phase.COMPLETE
    )


@pytest.mark.parametrize(
    "bad",
    [
        replace(AIR, ready=False),
        replace(AIR, offboard=False),
        replace(AIR, reset_count=1),
        GROUND,
    ],
)
def test_loss_stops_heartbeat_and_latches(bad):
    f = launch()
    assert not f.step(2.0, bad, None).heartbeat
    assert f.step(2.1, AIR, None).command.phase == Phase.ABORT


def test_disarm_or_command_is_not_touchdown():
    assert handoff().step(2.7, GROUND, None).command.phase == Phase.ABORT
    assert launch().step(3, AIR, None).command.phase == Phase.ABORT
    assert Flight(Mission()).step(0, ACTIVE, None).command.phase == Phase.ABORT


def test_inflight_heading_alignment_required_for_guidance():
    f = launch()
    waiting = replace(AIR, heading_ready=False)
    obs = Observation(2.0, 0, 0.3, 0.4, 3.0)
    cmd = f.step(2.0, waiting, obs).command
    assert cmd.phase == Phase.ACQUIRE and (cmd.north, cmd.east, cmd.down) == (0, 0, 0)
    assert f.step(2.05, AIR, obs).command.phase == Phase.ALIGN
    assert f.step(2.1, waiting, obs).command.phase == Phase.RECOVER


def test_preflight_failure_never_requests_arm():
    f = Flight(Mission())
    unready = replace(GROUND, preflight=False, offboard=True)
    for tick in range(205):
        assert not f.step(tick * 0.1, unready, None).request
    assert f.done and f.mission.phase == Phase.ABORT


def test_timeout_abort_remains_abort_after_emergency_landing():
    f = launch()
    f.step(2.0, AIR, Observation(2.0, 0, 0, 0, 3))
    for i in range(21, 43):
        out = f.step(i / 10, AIR, None)
    assert out.request == "land"
    f.step(4.3, AUTO, None)
    assert (
        f.step(4.4, replace(GROUND, detector_us=2), None).command.phase == Phase.ABORT
    )
    assert f.done and f.touchdown and f.reason == "supervisor abort"


@pytest.mark.parametrize("speed,cosine", [(2.05, 1), (0, 0.98), (float("nan"), 1)])
def test_stationary_gate_must_hold_continuously(speed, cosine):
    gate = GroundCheck()
    for i in range(20):
        assert not gate.update(i / 10, True, 0.05, 1)
    assert not gate.update(2, True, speed, cosine)
    for i in range(30, 50):
        assert not gate.update(i / 10, True, 0.05, 1)
    assert gate.update(5, True, 0.05, 1)
    assert not gate.update(5.5, True, 0.05, 1)


def test_preflight_alone_cannot_arm_an_unsettled_estimator():
    f = Flight(Mission())
    for i in range(30):
        assert not f.step(
            i / 10, replace(GROUND, offboard=True, settled=False), None
        ).request
    assert f.step(3, ACTIVE, None).command.phase == Phase.ABORT


def test_first_campaign_prearm_extrema_trip_the_stationary_gate():
    log = (
        Path(__file__).resolve().parents[4]
        / "results/phase2/sitl/attempts/preflight_51844728820.csv"
    )
    with log.open() as f:
        records = list(csv.DictReader(f))
    assert len(records) == 10
    for row in records:
        gate = GroundCheck()
        for i in range(20):
            gate.update(i / 10, True, 0.0, 1.0)
        # Separate recorded extrema bound the 2 s window. They need not
        # coincide. A violation of either bound invalidates the whole dwell.
        ok = gate.update(
            2,
            True,
            float(row["peak_speed_mps"]),
            cos(radians(float(row["peak_tilt_deg"]))),
        )
        assert ok == (row["scenario"] not in {f"nominal_{i:02d}" for i in range(5, 9)})
