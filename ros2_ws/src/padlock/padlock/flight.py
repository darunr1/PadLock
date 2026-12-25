"""SITL lifecycle. Decisions use PX4 telemetry and camera observations only."""

from dataclasses import dataclass, replace
from math import cos, isfinite, radians
from .mission import Command, Mission, Observation, Phase


def inject(obs: Observation | None, fault: str) -> Observation | None:
    if obs is None or fault == "missing":
        return None
    if fault == "stale":
        return replace(obs, stamp=obs.stamp - 1.0)
    if fault == "wrong":
        return replace(obs, tag_id=1)
    if fault == "invalid":
        return replace(obs, depth=float("nan"))
    raise ValueError(fault)


class GroundCheck:
    """Require a settled velocity and attitude estimate on the flat launch site."""

    def __init__(self):
        self.since = self.last = None

    def update(self, now, ready, speed_mps, down_cos):
        if (
            not ready
            or not 0 <= speed_mps <= 0.15
            or not cos(radians(3)) <= down_cos <= 1.000001
            or not isfinite(now)
        ):
            self.since = self.last = None
            return False
        if self.last is None or not 0 <= now - self.last <= 0.20:
            self.since = now
        self.last = now
        return now - self.since >= 2.0


@dataclass(frozen=True)
class State:
    ready: bool
    preflight: bool
    armed: bool
    offboard: bool
    auto_land: bool
    landed: bool
    detector_us: int
    z_m: float
    reset_count: int
    heading_ready: bool = True
    settled: bool = False


@dataclass(frozen=True)
class Output:
    command: Command
    heartbeat: bool = False
    request: str = ""


class Flight:
    def __init__(self, mission: Mission):
        self.mission = mission
        self.start = self.last = self.ground_z = self.reset = None
        self.airborne = self.auto_seen = self.touchdown = False
        self.terminal_s = None
        self.detector_at_land = 0
        self.request_s = -100.0
        self.reason = ""
        self.done = False
        self.disarmed_confirmation = False
        self.arm_requested = False

    def fail(self, reason):
        self.reason = reason
        self.mission.phase = Phase.ABORT
        self.done = True
        return Output(Command(Phase.ABORT))

    def request(self, now, name):
        if now - self.request_s < 0.5:
            return ""
        self.request_s = now
        return name

    def step(self, now: float, s: State, obs: Observation | None) -> Output:
        if self.done:
            return Output(Command(self.mission.phase))
        if not isfinite(now) or (
            self.last is not None and not 0 < now - self.last <= 0.35
        ):
            return self.fail("clock jump or controller stall")
        self.last = now
        if not s.ready or not isfinite(s.z_m):
            return self.fail("telemetry or readiness lost")
        if self.start is None:
            if s.armed or not s.landed:
                return self.fail("unexpected initial state")
            self.start = now
        if self.ground_z is None:
            if now - self.start > 20:
                return self.fail("mode or arm timeout")
            if not s.armed:
                req = ""
                if now - self.start >= 1.25:
                    if not s.offboard:
                        req = self.request(now, "mode")
                    elif s.preflight and s.landed and s.settled:
                        req = self.request(now, "arm")
                        self.arm_requested |= req == "arm"
                return Output(Command(Phase.INIT), True, req)
            if not s.offboard or not self.arm_requested or now - self.start < 1.25:
                return self.fail("unexpected arm")
            self.ground_z, self.reset = s.z_m, s.reset_count
        if self.terminal_s is None:
            if not s.armed or not s.offboard or s.reset_count != self.reset:
                return self.fail("offboard, arm or height reference lost")
            self.airborne |= not s.landed
            # PX4 final magnetometer alignment can require flight. Until
            # then allow only vertical takeoff and never use visual guidance.
            cmd = self.mission.step(
                now, self.ground_z - s.z_m, obs if s.heading_ready else None
            )
            if cmd.phase not in (Phase.LAND, Phase.ABORT):
                return Output(cmd, True)
            if cmd.phase == Phase.ABORT:
                self.reason = "supervisor abort"
            self.terminal_s = now
            self.detector_at_land = s.detector_us
            self.request_s = -100.0
        # LAND and supervised abort both relinquish guidance. Do not keep
        # writing trajectory setpoints once PX4 takes over.
        if now - self.terminal_s > 30:
            return self.fail("landing timeout")
        self.auto_seen |= s.auto_land
        if (
            self.auto_seen
            and self.airborne
            and s.landed
            and s.detector_us > self.detector_at_land
        ):
            self.touchdown = True
        if not s.armed:
            if not (self.touchdown and s.landed):
                return self.fail("disarm without confirmed touchdown")
            self.done = True
            self.disarmed_confirmation = True
            if self.mission.phase == Phase.LAND:
                self.mission.step(now, self.ground_z - s.z_m, None, landed=True)
                if self.mission.phase != Phase.COMPLETE:
                    self.reason = "mission deadline"
        elif not s.auto_land:
            if self.auto_seen or not s.offboard or now - self.terminal_s > 3:
                return self.fail("landing handoff failed")
            return Output(Command(self.mission.phase), True, self.request(now, "land"))
        return Output(Command(self.mission.phase))
