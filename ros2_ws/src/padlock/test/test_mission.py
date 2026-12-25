from math import hypot, inf, nan

import pytest
from padlock.mission import Command, Config, Mission, Observation, Phase


def target(now, n=0, e=0):
    return Observation(now, 0, n, e, 3)


def acquiring():
    m = Mission()
    assert m.step(0, 0, None).phase == Phase.TAKEOFF
    assert m.step(0.1, 1, None).down < 0
    assert m.step(0.2, 3, None).phase == Phase.ACQUIRE
    return m


def descending():
    m = acquiring()
    for tick in range(3, 8):
        t = tick / 10
        assert m.step(t, 3, target(t)) == Command(Phase.ALIGN)
    assert m.step(0.8, 3, target(0.8)).down == m.cfg.descent_speed
    return m


def test_wait_and_timeout():
    m = Mission()
    assert m.step(0, 0, target(0), ready=False) == Command(Phase.INIT)
    assert m.step(90, 0, None, ready=False) == Command(Phase.ABORT)
    assert acquiring().step(5.3, 3, None) == Command(Phase.ABORT)


def test_bounds_and_alignment_loss():
    m = descending()
    cmd = m.step(0.9, 2, target(0.9, -2, 2))
    assert cmd.phase == Phase.ALIGN and cmd.down == 0
    assert cmd.north < 0 < cmd.east
    assert hypot(cmd.north, cmd.east) == pytest.approx(m.cfg.max_speed)
    assert m.step(1, 2, target(1)) == Command(Phase.ALIGN)


@pytest.mark.parametrize(
    "bad",
    [
        None,
        target(0.6),
        target(0.75),
        target(1.0),
        target(nan),
        target(0.9, inf),
        target(0.9, 0, nan),
        Observation(0.9, 1, 0, 0, 3),
        Observation(0.9, 0, 0, 0, 0),
    ],
)
def test_invalid_observation_blocks_even_near_handoff(bad):
    assert descending().step(0.9, 0.5, bad) == Command(Phase.RECOVER)


def test_reacquisition_needs_new_dwell():
    m = descending()
    assert m.step(0.9, 2, None) == Command(Phase.RECOVER)
    for tick in range(10, 15):
        t = tick / 10
        assert m.step(t, 2, target(t)) == Command(Phase.ALIGN)
    assert m.step(1.5, 2, target(1.5)).phase == Phase.DESCEND


def test_no_blind_descent_across_long_tick_gap_or_stale_frame():
    m = descending()
    assert m.step(1.2, 2, target(1.2)) == Command(Phase.RECOVER)
    m = descending()
    assert m.step(0.95, 2, target(0.8)).phase == Phase.DESCEND
    assert m.step(1.01, 2, target(0.8)) == Command(Phase.RECOVER)


def test_recovery_deadline_and_abort_latch():
    m = descending()
    m.step(0.9, 2, None)
    assert m.step(3, 2, target(3)) == Command(Phase.ABORT)
    assert m.step(3.1, 2, target(3.1)) == Command(Phase.ABORT)


def test_ready_loss_and_clock_fault():
    assert descending().step(0.9, 1, target(0.9), ready=False) == Command(Phase.ABORT)
    assert descending().step(0.7, 1, target(0.7)) == Command(Phase.ABORT)


def test_terminal_handoff_requires_touchdown_confirmation():
    m = descending()
    assert m.step(0.9, 0.5, target(0.9)) == Command(Phase.LAND)
    assert m.step(1, 0.45, None) == Command(Phase.LAND)
    assert m.step(2, 0, None, landed=True) == Command(Phase.COMPLETE)


def test_bad_settings():
    with pytest.raises(ValueError):
        Config(descent_speed=-1)
    with pytest.raises(ValueError):
        Config(dwell_s=0.1)
